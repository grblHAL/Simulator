/*
  simulator.c - functions to simulate how the buffer is emptied and the
                stepper interrupt is called

  Part of Grbl Simulator

  Copyright (c) 2012-2014 Jens Geisler
  Copyright (c) 2014-2015 Adam Shelly

  2020 - modified for grblHAL by Terje Io

  Grbl is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Grbl is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Grbl.  If not, see <http://www.gnu.org/licenses/>.
*/

#include <stdio.h>
#include <stdbool.h>
#include <stdlib.h>
#include <unistd.h>

#include "simulator.h"
#include "eeprom.h"
#include "mcu.h"
#include "driver.h"

#include "grbl/grbl.h"

void sim_nop (void)
{
}

sim_vars_t sim = {
    .on_init = sim_nop,
    .on_tick = sim_nop,
    .on_byte = sim_nop,
    .on_shutdown = sim_nop
};

// Setup 
void init_simulator (void)
{
    sim.baud_ticks = F_CPU / 115200;

    sim.on_init();
}

// Shutdown simulator - call exit hooks, save eeprom is taken care of in atexit handler
void shutdown_simulator (void)
{
    sim.on_shutdown();
}

void simulate_hardware (bool do_serial)
{
    //do one tick
    sim.masterclock++;
    // sim_time is derived lazily from masterclock where it is consumed (see
    // print_steps in grbl_interface.c). Computing it here every tick was a
    // needless u64->float convert + divide at 16 M ticks/s. The lazy expression
    // uses the exact same (float)masterclock/(float)F_CPU rounding, so -r
    // step-report timestamps stay byte-identical.

    mcu_master_clock();

    if (do_serial)
        simulate_serial();
/*
    mcu_gpio_in(&gpio[LIMITS_PORT0], sys_position[X_AXIS] >= 250 ? 1 : 0, 1);
    mcu_gpio_in(&gpio[LIMITS_PORT1], sys_position[X_AXIS] >= 280 ? 1 : 0, 1);
*/
  //TODO:
  //  check limit pins,  call pinchange interrupt if enabled
  //  can ignore pinout int vect - hw start/hold not supported
}

// Grow/shrink the per-frame tick budget without integer overflow: event skipping
// lets a frame cover a huge simulated span, so the running product must be
// clamped in the double domain before converting back.
static uint64_t scale_ticks_per_frame (uint64_t ticks, double factor, uint64_t max)
{
    double scaled = (double)ticks * factor;

    return scaled >= (double)max ? max : (scaled < 1.0 ? 1 : (uint64_t)scaled);
}

// Runs the hardware simulator at the desired rate until sim.exit is set
void sim_loop (void)
{
    // Control frame length trades throughput overhead against interactive
    // latency: serial input is only polled during a frame's simulation burst,
    // so a byte arriving while we sleep waits for the next frame - the frame
    // length is the worst-case added response latency at -t 1. With the
    // event-skipping tick loop a frame's bookkeeping is cheap, so 20 ms (was
    // 100 ms) costs nothing measurable while cutting mean '?'-to-report
    // latency from ~45 ms to ~10 ms. Much smaller would run into
    // platform_sleep() resolution (1 ms on Windows, and only with
    // timeBeginPeriod(1) - see platform_windows.c).
    const uint32_t control_frame_ns = 20 * 1000 * 1000; // in real time

    // prevent runaway growth of (and undefined conversions to) the tick budget
    // now that event skipping allows huge simulated spans per control frame
    const uint64_t max_ticks_per_frame = (uint64_t)1 << 40;

    uint64_t ticks_per_frame = F_CPU / 100; // start simulating a few ticks before entering the control loop
    uint64_t target_ticks = ticks_per_frame;
    uint32_t ns_prev = platform_ns();
    uint64_t next_byte_tick = F_CPU;   //wait 1 sec (sim time) before reading IO.
    // with a speed-up set, one frame never covers more simulated time than one control frame at that speed-up
    const uint64_t nominal_ticks_per_frame = args.speedup
                    ? scale_ticks_per_frame(1, F_CPU / 1e9 * control_frame_ns * args.speedup, max_ticks_per_frame)
                    : max_ticks_per_frame;

    while (sim.exit != exit_OK  ) { //don't quit until idle

        uint32_t ns_frame_start = platform_ns(); // what simulating this frame costs in real time
        uint64_t frame_start_ticks = sim.masterclock;

        while (sim.masterclock < target_ticks) {

            // Jump over ticks where provably nothing happens: no timer expiry or
            // reload, no pending GPIO interrupt, no serial byte due. ISRs still
            // fire at exactly the tick they would in tick-by-tick simulation.
            // Step reporting (-r) samples state every tick, so it forces the
            // tick-by-tick path to keep its output identical.
            if (args.step_time == 0.0 && sim.masterclock < next_byte_tick) {
                uint64_t limit = next_byte_tick - sim.masterclock;
                uint64_t remaining = target_ticks - sim.masterclock;
                if (remaining < limit)
                    limit = remaining;
                if (limit > MCU_MAX_SKIP)
                    limit = MCU_MAX_SKIP;
                uint32_t skip = mcu_ticks_to_event((uint32_t)limit);
                if (skip) {
                    mcu_skip_ticks(skip);
                    sim.masterclock += skip;
                    // sim_time is derived lazily from masterclock in print_steps.
                    if (sim.masterclock == target_ticks)
                        break; // frame budget used up by the jump
                }
            }

            // only read serial port as fast as the baud rate allows
            bool read_serial = (sim.masterclock >= next_byte_tick);

            // do low level hardware
            simulate_hardware(read_serial);

            // do app-specific per-tick processing
            sim.on_tick();

            if (read_serial) {
                // baud rate is for symbols and UART has 1 bit per symbol.
                // with a typical 8N1 serial, we need 10 symbols per byte
                next_byte_tick += sim.baud_ticks * 10;
                // do app-specific per-byte processing
                sim.on_byte();
            }

            // prevent overlong catchup with target ticks and waiting at the end
            if (sim.exit == exit_OK)
                return;
            // the stepper is waiting for the grbl thread (mcu.c): end the frame here and give the host a moment to
            // run it, instead of ticking on one by one with nothing able to move
            if (sim.stepper_held) {
                sim.stepper_held = false;
                target_ticks = sim.masterclock;
                platform_sleep(100);
                break;
            }
        }

        // The frame just simulated stands for ticks_done / F_CPU seconds of machine time, which at a speed-up of N
        // is that divided by N in real time: sleep whatever of it the simulating did not use.
        uint32_t ns_now = platform_ns();
        uint32_t ns_busy = ns_now - ns_frame_start;
        if (ns_busy == 0)
            ns_busy = 1;
        uint64_t ticks_done = sim.masterclock - frame_start_ticks;
        if (args.speedup) {
            double wanted_ns = (double)ticks_done * 1e9 / F_CPU / args.speedup;
            if (wanted_ns > (double)ns_busy) {
                // the host has been fast enough: wait out the rest of the frame's real time
                platform_sleep((long)((wanted_ns - (double)ns_busy) / 1000.0));
                ticks_per_frame = nominal_ticks_per_frame;
            } else {
                // the host has been too slow for the asked speed-up: do not wait, and schedule only as many ticks
                // as fit one control frame at the speed just measured, so frames do not grow longer and longer
                ticks_per_frame = scale_ticks_per_frame(ticks_done ? ticks_done : 1, (double)control_frame_ns / ns_busy, nominal_ticks_per_frame);
            }
        } else {
            // aim to maximize the simulated ticks thoughput by filling the control frame
            // completely, based on our current knowledge of the time it takes to simulate ticks.
            ticks_per_frame = scale_ticks_per_frame(ticks_per_frame, (double)control_frame_ns / ns_busy, max_ticks_per_frame);
        }
        // report the speed-up actually reached over the whole frame, sleep included
        uint32_t ns_after = platform_ns();
        uint32_t ns_elapsed = ns_after - ns_prev;
        if (ns_elapsed == 0)
            ns_elapsed = 1;
        ns_prev = ns_after;
        sim.speedup = (double)ticks_done / (F_CPU / 1e9 * ns_elapsed);
        target_ticks += ticks_per_frame;
    }
}

// Print serial output to args.serial_out_file
void sim_serial_out (uint8_t data)
{
    static uint8_t buf[128] = {0};
    static uint8_t len = 0;
    static bool continuation = 0;

    buf[len++] = data;
    // print when we get to newline or run out of buffer
    if(data == '\n' || data == '\r' || len >= 127) {
        if (args.comment_char && !continuation)
            fprintf(args.serial_out_file, "%c ", args.comment_char);
        buf[len] = '\0';
        fprintf(args.serial_out_file, "%s", buf);
        // don't print comment on next line if we are just printing to avoid buffer overflow
        continuation = (len >= 128); 
        len = 0;
    }
}

// Print serial output to sim.socket_fd stream
void sim_socket_out (uint8_t data)
{
    static uint8_t buf[128] = {0};
    static uint8_t len = 0;
    static bool continuation = 0;

    buf[len++] = data;
    // Send only on '\n' (grblHAL lines end "\r\n") or when the buffer is full,
    // so a whole line goes out as ONE send(). Flushing on '\r' too used to
    // split every line into body+"\r" and a lone "\n" segment; with Nagle the
    // trailing byte could stall behind the peer's delayed ACK (~200 ms on
    // Windows), making senders' status updates lag by a poll period.
    if(data == '\n' || len >= 127) {
//        if (args.comment_char && !continuation)
//            fprintf(args.serial_out_file, "%c ", args.comment_char);
#ifdef WIN32
        if(sim.socket_fd != INVALID_SOCKET) {
            if(send(sim.socket_fd, buf, len, 0) == SOCKET_ERROR)
                exit(-10);
        }
#else
        if(sim.socket_fd) {
            if(write(sim.socket_fd, buf, len) < 0)
                exit(-10);
        }
#endif
        // don't print comment on next line if we are just printing to avoid buffer overflow
        continuation = (len >= 128); 
        len = 0;
    }
}

