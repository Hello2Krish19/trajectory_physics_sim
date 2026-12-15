Just somewhere to throw in my thoughts for how I'm going to do the Gold impl

Why the solver slows down right now:

1. Single-core search: solveShot checks up to 11 headings by 20 angles by 40 speeds (8,800 guesses) one at a time on a single CPU core while other cores sit idle.

2. Wasted path recording: simulate builds and discards thousands of trajectory point lists for failed guesses, even though only the single winning shot is drawn.

3. Heavy object allocation: every 0.005s physics step creates dozens of temporary Vector3 objects, causing frequent garbage collection pauses across millions of steps.

4. UI thread blocking: the GUI runs the search on the Swing event thread, freezing the window during long or out-of-range solves, which is why I see that freezing glitch.



How I will optimize it:


Step 1 - Parallel Search Across CPU Cores

- Add solveShotParallel, multi-threading wrapper for solveShot 

- Split the heading-by-angle grid into independent tasks so all cores test different angles at the same time.



Step 2 - Deterministic Tie-Breaking

- Isolate the best result inside each heading-angle task so tasks do not depend on execution order.

- Reduce results in fixed grid order with a strict less-than check so parallel and sequential runs always return the exact same answer.



Step 3 - Equivalence Tests and Benchmark

- Add a JUnit test confirming solveShot and solveShotParallel match on all target types.

- Add a CLI benchmark flag to measure sequential vs parallel runtime and speedup on your CPU.



Step 4 - Background GUI Solving and Cancellation

- Run solveShotParallel on a background SwingWorker so the window stays responsive.

- Check thread interruption inside the speed search loop so changing inputs mid-run cancels stale work immediately.



Step 5 - Zero-Allocation RK4 Loop

- Skip recording trajectory path lists during search guesses and only record the final winning shot.

- Replace temporary Vector3 allocations inside rk4Step with plain double variables so all CPU cores scale without garbage collection bottlenecks.


