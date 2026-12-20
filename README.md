SuspensionSim — Quarter-Car Dynamics

A fully interactive quarter-car suspension simulator built as a dynamic engineering dashboard.

This project models vertical vehicle body motion using second-order differential equations and provides real-time visualization of system behavior, resonance characteristics, and damping performance.

Overview

SuspensionSim simulates a classical quarter-car model, representing:

Sprung mass (vehicle body)

Spring stiffness

Damping coefficient

Road excitation input

The governing equation:

𝑚
𝑥
′
′
+
𝑐
(
𝑥
′
−
𝑟
′
)
+
𝑘
(
𝑥
−
𝑟
)
=
0
mx
′′
+c(x
′
−r
′
)+k(x−r)=0

Where:

m = vehicle mass

c = damping coefficient

k = spring stiffness

x = body displacement

r = road displacement

The system is solved numerically and visualized in an interactive interface.

Features
Engineering Simulation

Time-domain suspension response

Numerical integration of second-order ODE

Road excitation modeling

Stability and resonance behavior analysis

Dynamic Dashboard UI

Real-time parameter sliders

Clean industrial-style interface

Live metric feedback

Performance classification (Good / Warning / Critical)

Frequency Response Analysis

Excitation frequency sweep

Resonance peak identification

Amplitude vs frequency graph

Natural frequency visualization

Parameters Adjustable in Interface

Vehicle mass (kg)

Spring stiffness (N/m)

Damping coefficient (Ns/m)

Road input characteristics

Live recalculation of:

Natural frequency

Damping ratio

System classification

Response amplitude

Engineering Concepts Demonstrated

Newton’s Second Law

Second-order differential systems

Damping ratio classification:

Underdamped

Critically damped

Overdamped

Resonance phenomena

Frequency response curves

Numerical methods for ODE solving

Control-system style system behavior interpretation

Technical Stack

Frontend:

HTML5

CSS3 (custom industrial UI design)

Responsive layout with grid system

Custom engineering-themed design system

Simulation Logic:

Second-order dynamic system modeling

Numerical integration

Parameter-driven recalculation

Why This Project Matters

This project demonstrates:

Applied physics knowledge (Physics I)

Calculus II concepts (second-order differential equations)

Numerical modeling skills

Engineering system interpretation

Clean UI/UX thinking for technical tools

Self-directed project development

It bridges mechanical engineering fundamentals with software implementation.

Future Improvements

Planned extensions:

Unsprung mass (full quarter-car model)

Tire stiffness modeling

Random road profile input

Comfort metric (RMS acceleration)

Optimization module for ride comfort vs performance

Streamlit / Web deployment version

GitHub Pages deployment

Python Core (suspension_core.py)

A Python version of the same model, built for reliability and fatigue work.

Same equation and RK4 solver as the dashboard

ISO 8608 random road profiles (classes A to H) at a chosen vehicle speed

Outputs spring force (with and without static preload), damper force, suspension travel, and body acceleration over time

Tests check it against the analytical transmissibility, the damped natural frequency, and the ISO 8608 road variance

pip install -r requirements.txt
python suspension_core.py        # demo plot on a class C road
python -m pytest                 # run the checks

Example:

from suspension_core import QuarterCar, iso8608_road, simulate
car = QuarterCar(m=250, k=15000, c=1500)
road = iso8608_road("C", speed=20, distance=1000)
out = simulate(car, road)
out["spring_force_total"]  # N, time history for fatigue analysis

How to Run

Web dashboard: download index.html and double-click it. It runs in any browser, offline, with no install.

Python core: pip install -r requirements.txt, then python suspension_core.py

Author
Obi Umeh 
Aspiring Mechanical Engineer
Interested in dynamic systems, simulation, and applied physics
