===========
Constraints
===========

A **constraint** is a mathematical rule that restricts how bodies are allowed to move relative to each other. Each step, the solver looks at the rules and adjusts the bodies' motion until they are satisfied as well as possible.

Constraints are the core of a physics library, just like how shaders are the core of a graphics library. Collisions are also modeled as constraints under the hood.

Anatomy of a constraint
=======================

The base constraint (:cpp:struct:`nvConstraint`) type defines the necessities for a two-body constraint. It has no actual rule, it's just a type.

Actual constraints with rules build on top of this base type.

Distance constraint
===================

A distance constraint links two points on two bodies with a hard connection. It acts as if the two bodies were connected with a solid bar of a given length. The bodies are free to move and rotate however they like, as long as the two anchor points stay exactly that far apart.

.. image:: /_static/fig_distance_constraint0.png

Soft distance constraints
-------------------------

A distance constraint can also be a springs (called a "soft constraint" in the codebase). Once the soft parameter is enabled, the constraint stops being a rigid bar and uses spring properties to simulate the soft constraint. Instead of the usual mass-dependent stiffness value used to represent springs, Nova uses a more intuitive spring formulation, described by two parameters:

* **hertz** is the natural frequency of the spring in cycles per second. Higher is stiffer. It is independent of mass, so the same value feels the same on a light body and a heavy one. Keep it below at least half of the simulation step rate.

* **damping** is the dimensionless damping ratio. Below 1, the spring oscillates around its rest length (bouncy). At exactly 1, it is critically damped and returns to equilbrium as fast as possible. Above 1, it is heavily damped (sluggish).

.. image:: /_static/fig_distance_constraint1.png

Hinge constraint
================

A hinge, also known as revolute or ball, constraint allows the bodies to rotate around a common point. Ensuring the relative orientation of the bodies remains fixed.

The bodies cannot slide apart the anchor point, but they are free to swing around it, like a door on its hinge or a pendulum on a pin.

.. image:: /_static/fig_hinge_constraint0.png

You can restrict the rotation around the hinge inside a specific circular
sector using the lower and upper angle limits.

.. image:: /_static/fig_hinge_constraint1.png