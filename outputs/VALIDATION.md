# Numerical validation

Nonlinear frictionless open-loop conservation checks, 8 seconds:

- Maximum energy drift: 1.04e-10 J
- Maximum momentum drift: 6.62e-11 kg m/s

Both checks passed at a 1e-6 absolute threshold.

The initial-angle sweep uses the same gains and nonlinear plant. Settling time is the first saved time after the last excursion outside +/-0.5 degree, over a 10 s observation window; it does not establish infinite-time stability. See initial_angle_sweep.csv. Cart position is not regulated.
