# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 1.4386 | 0.0523 | 1.240 | 0 |
| circle_fixed_heading | nominal | body_ltv_mpc | 1.0733 | 0.3220 | 1.455 | 0 |
| circle_tangent_heading | nominal | map_baseline | 1.4730 | 0.2897 | 1.697 | 0 |
| circle_tangent_heading | nominal | body_ltv_mpc | 1.2363 | 0.8798 | 2.411 | 2 |
| constraint_validation | inactive | body_ltv_mpc | 0.0000 | 0.0000 | 0.435 | 0 |
| constraint_validation | command_saturation | body_ltv_mpc | 1.2659 | 0.3302 | 3.805 | 27 |
| constraint_validation | rate_active | body_ltv_mpc | 1.1601 | 0.3250 | 2.802 | 0 |
| constraint_validation | history_infeasible | body_ltv_mpc | 7.2550 | 1.9882 | 6.910 | 32 |
