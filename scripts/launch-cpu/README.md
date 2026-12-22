# Measure System Settings launch on macOS

Run from this directory on a logged-in desktop with System Settings closed.
The launcher requests one new instance, observes window metadata, and asks
only that instance to quit if it remains in front. Leave it in front and
avoid interacting with it until the measurement finishes.

```sh
python3 -B test_thread_probe.py
clang -O2 maincpu.c -o /tmp/tb710-maincpu
python3 -B thread_probe.py script launch.js /tmp/tb710-maincpu | sh > launch.log
python3 -B thread_probe.py launch.log
```

The interval covers launch completion to first window, with warm files and
a new process. Missing samples, reused processes and changing thread IDs do
not give valid measurements. Keep the raw log private. Report timing and
sample coverage for each run along with the power mode and build.
