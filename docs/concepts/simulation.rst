=============================
How Does The Simulation Work?
=============================

The physics simulation is a loop that repeatedly asks one question: *"if this is how the world looks right now, how will it look a tiny moment later?"*

Nova doesn't model continuous time. It models a series of snapshots, much like frames in a film. At any moment the simulation holds the state of the world. Advancing the simulation means taking that state and computing the next one, an amount of time later. That amount of time is called the **time step** (shortened to ``dt``), and the act of computing the next snapshot is called **stepping** (using :cpp:func:`nvSpace_step`).

.. image:: /_static/fig_time_step.png

Everything is built on that idea. You create bodies and constraints, call the step function over and over, and read back the new state after each call. Nova never advances on its own. Time only moves when you step.

.. code-block:: c

    nvSpaceSettings *settings = nvSpace_get_settings(space);
    settings.dt = 1.0f / 60.0f; // Our time step is 0.016 seconds (60 Hz)

    // With this time step length, if you called the `step` function 60 times,
    // it means you had simulated one second of physics.

    // A typical simulation loop.
    while (running) {
        nvSpace_step(space); // Advance the simulation by the specified timestep
        your_render_func(space); // Read the new state and render it
    }

Under the hood: one step
========================

When you call the step function, Nova does the following, in this order. This is a summary for key points, if you're curious about the technicalities, you can read the implementation of ``nvSpace_step`` function.

* **Find potential collisions.** Nova first uses a BVH-tree to rule out pairs that are obviously far apart and collect *potentially* colliding ones. This is called the **broad phase**.

* **Work out exact contacts.** For each pair that survived, Nova checks whether the shapes really overlap and, if so, calculates the exact geometry of their contact point. This is the **narrow phase**.

* **Solve constraints and contacts.** Nova uses Projected Gauss-Seidel with Baumgarte stabilization as it's solver. This is the heart of the simulation step. Every constraint restricts how bodies can move, so the solver iteratively solves the current constraints until all of them are satisfied as well as possible.

.. _the-solver:

The solver
----------

Constraints and contacts often depend on each other. A box resting on another box that rests on the ground is pushed on by both, and fixing one contact disturbs the other. Solving them all exactly at once is expensive, so Nova solves them **iteratively**. This is less accurate than a direct/global solver. However it is much, much more efficient and suitable for games.

This means the result is an approximation, and more passes give a better approximation. It is also why stiff, heavy stacks can look slightly squishy or jittery if the solver doesn't get enough passes.

Accuracy versus cost
--------------------

The time step, substep amount and the solver's iteration count are the main dials for quality. Smaller steps and more iterations give a more accurate and more stable simulation, and both cost more CPU time. Nova's defaults aim for a reasonable balance for game development. If you have different requirements, you can read :cpp:struct:`nvSpaceSettings` fields for more technical descriptions.

Choosing a time step
====================

Use a **fixed** time step, and keep it the same on every call.

It is tempting to pass in the real time that passed since the last frame (often returned by clock objects in game libraries), since that keeps the simulation in sync with the rendering framerate. This *may* cause trouble:

- Nova uses Symplectic Euler as the integrator. A step that suddenly doubles in length may make a stable scene explode.
- Results are no longer reproducible. The same inputs produce different outcomes depending on how fast the frames ran, which makes bugs very hard to track down. Even if you have ``determinism`` enabled.
- Stiffness values, such as a soft constraint's ``hertz``, only behave as expected if the step rate is predictable.

If your rendering frame rate differs from your physics rate, you can decouple them! `Gaffer on Games' "Fix your Timestep!" article <https://gafferongames.com/post/fix_your_timestep/>`__ is an amazing starting point.

Things to watch out for
=======================

**Fast, small objects can pass through thin ones.** As mentioned above, Nova simulates the world in **discrete** time steps. An object that travels farther than the thickness of a wall in a single step may never be seen overlapping it. This is called *tunneling*. You may use multiple substeps, thicker walls, or slower objects. *Continous Collision Detection* is in my roadmap, but not currently a feature of the library.

**Very different masses are hard on the solver.** A very heavy body resting on a very light one, or connected to it by a constraint, converges slowly. Where possible, keep mass ratios moderate.

**Units matter.** The solver works best when objects have reasonable sizes. See :doc:`../getting_started/units` for details.