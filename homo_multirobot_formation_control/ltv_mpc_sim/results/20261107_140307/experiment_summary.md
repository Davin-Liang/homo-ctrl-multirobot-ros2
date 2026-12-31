# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.6926 | 0.3995 | 5.236 | 1 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.6926 | 0.3995 | 6.902 | 0 |
| circle_tangent_heading | nominal | map_baseline | 0.6926 | 1.2761 | 6.446 | 1 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.6926 | 1.2761 | 6.337 | 0 |
| horizon_comparison | N20 | map_baseline | 0.6926 | 1.2761 | 6.546 | 1 |
| horizon_comparison | N20 | body_ltv_mpc | 0.6926 | 1.2761 | 6.606 | 0 |
| horizon_comparison | N30 | map_baseline | 0.6926 | 1.2761 | 20.982 | 1 |
| horizon_comparison | N30 | body_ltv_mpc | 0.6926 | 1.2761 | 16.526 | 0 |
| horizon_comparison | N40 | map_baseline | 0.6926 | 1.2761 | 35.018 | 1 |
| horizon_comparison | N40 | body_ltv_mpc | 0.6927 | 1.2761 | 34.417 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.6926 | 0.3995 | 7.621 | 0 |
| parameter_mismatch | nominal | body_ltv_mpc | 0.6926 | 1.2761 | 6.354 | 0 |
| parameter_mismatch | delay_0.30 | body_ltv_mpc | 0.6919 | 1.2754 | 7.150 | 0 |
| parameter_mismatch | delay_0.375 | body_ltv_mpc | 0.6929 | 1.2764 | 6.593 | 2 |
| parameter_mismatch | delay_0.40 | body_ltv_mpc | 0.6930 | 1.2765 | 6.166 | 2 |
| parameter_mismatch | tau_0.34 | body_ltv_mpc | 0.6925 | 1.2760 | 6.383 | 0 |
| parameter_mismatch | tau_0.52 | body_ltv_mpc | 0.6927 | 1.2762 | 6.614 | 2 |
| parameter_mismatch | tau_asymmetric | body_ltv_mpc | 0.6927 | 1.2761 | 7.033 | 2 |
