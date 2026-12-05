# Two-tank water level control: state-space design

Modern Control Systems course project (AASTU, Electromechanical Engineering, 2025/26).
Team: Kirubel Girma, Mikiyas Elias, Hailegiorgis Tesfaye.

Two coupled tanks (A1 = A2 = 1 m², inter-tank coefficient k12 = 0.5, outflow k2 = 0.3). The pump feeds tank 1 and the
sensor reads tank 2 (y = 0.3·h2). The goal is to hold h2 at a reference while only h2 is measured.

## What the analysis covers (`two_tank_analysis_FINAL.m`)
1. State-space model from the mass balance, linearised flows
2. Eigenvalues and characteristic polynomial (open-loop stability)
3. Transfer function Y(s)/U(s)
4. State controllability and output controllability
5. Observability
6. Pole placement: state-feedback gain K
7. Luenberger observer gain L, so h1 is estimated from h2 alone
8. Closed-loop simulation with the observer: reference tracking and estimation error → 0

## Simulink model (`two_tank_simulink_FINAL.m` → `TwoTankFinal.slx`)
The script builds the closed loop from basic Gain/Sum/Integrator blocks (no State-Space block), so the structure of
A, B, C, K and L stays visible. Three scopes: h1/h2 (stability), r vs y (tracking), h1 vs ĥ1 (observer).

## Run
```matlab
two_tank_analysis_FINAL        % prints every step and plots the responses
two_tank_simulink_FINAL        % builds the Simulink model, then press Run
```
Report: `Two_Tank.docx`.
