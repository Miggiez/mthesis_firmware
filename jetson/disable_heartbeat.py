#!/usr/bin/env python3
"""Disable the Jetson-side heartbeat thread in main.rs.

Wraps the heartbeat in a named const flag so it can be re-enabled by flipping
one value, rather than deleting the code.
"""
import pathlib, sys

p = pathlib.Path.home() / "sorting" / "src" / "main.rs"
src = p.read_text()

old = """    // 2. Background Heartbeat Thread: feeds the ESP32 link watchdog at 10 Hz.
    //    Uses lock() (blocking), NOT try_lock(): a skipped heartbeat means the
    //    ESP32's 1 s watchdog expires and forces the outputs OFF, so the
    //    heartbeat must not be starved by a command. Each poll is a single
    //    32-byte transfer (tens of microseconds), so the lock is held briefly.
    let hb_link = Arc::clone(&link);
    thread::spawn(move || {
        loop {
            thread::sleep(Duration::from_millis(100));
            match hb_link.lock() {
                Ok(mut locked) => {
                    if let Err(e) = locked.poll_status() {
                        eprintln!("[Heartbeat] poll failed: {}", e);
                    }
                }
                Err(e) => {
                    eprintln!("[Heartbeat] link mutex POISONED: {}", e);
                    return;
                }
            }
        }
    });"""

new = """    // 2. Background Heartbeat Thread - DISABLED FOR AN EXPERIMENT.
    //    Set ENABLE_HEARTBEAT back to true to restore normal operation.
    //
    //    WHY IT EXISTS: the ESP32 firmware force-releases the solenoid and
    //    stops the conveyor if no SPI frame arrives within LINK_TIMEOUT_MS.
    //    This thread feeds that watchdog so outputs persist while idle.
    //
    //    WHY IT IS OFF: to test whether the heartbeat itself is what prevents
    //    commands from being seen. With no heartbeat running there is no
    //    competing traffic on the bus, so a command sent here is the ONLY
    //    frame in flight. If commands work with the heartbeat off but not on,
    //    the heartbeat is the culprit.
    const ENABLE_HEARTBEAT: bool = false;

    if ENABLE_HEARTBEAT {
        let hb_link = Arc::clone(&link);
        thread::spawn(move || {
            loop {
                thread::sleep(Duration::from_millis(100));
                match hb_link.lock() {
                    Ok(mut locked) => {
                        if let Err(e) = locked.poll_status() {
                            eprintln!("[Heartbeat] poll failed: {}", e);
                        }
                    }
                    Err(e) => {
                        eprintln!("[Heartbeat] link mutex POISONED: {}", e);
                        return;
                    }
                }
            }
        });
        println!(">> [Heartbeat] ENABLED (10 Hz)");
    } else {
        println!(">> [Heartbeat] DISABLED - ESP32 watchdog will trip after its timeout");
    }"""

if old not in src:
    print("ERROR: heartbeat block not found verbatim", file=sys.stderr)
    sys.exit(1)

src = src.replace(old, new)
p.write_text(src)
print("heartbeat disabled via ENABLE_HEARTBEAT = false")
