# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.1211 | 0.1250 | 1.097 | 52 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.0763 | 0.0881 | 0.725 | 0 |
| circle_tangent_heading | nominal | map_baseline | 1.0138 | 1.5770 | 5.122 | 463 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.797 | 0 |
| horizon_comparison | N20 | map_baseline | 1.0138 | 1.5770 | 4.452 | 463 |
| horizon_comparison | N20 | body_ltv_mpc | 0.0759 | 0.4577 | 0.682 | 0 |
| horizon_comparison | N30 | map_baseline | 1.0542 | 1.5769 | 32.002 | 462 |
| horizon_comparison | N30 | body_ltv_mpc | 0.0749 | 0.4577 | 1.972 | 0 |
| horizon_comparison | N40 | map_baseline | 1.0952 | 1.5768 | 54.833 | 462 |
| horizon_comparison | N40 | body_ltv_mpc | 0.0744 | 0.4577 | 3.484 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.0763 | 0.0881 | 0.718 | 0 |
| parameter_mismatch | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.787 | 0 |
| parameter_mismatch | delay_0.30 | body_ltv_mpc | 0.0732 | 0.4460 | 0.784 | 0 |
| parameter_mismatch | delay_0.375 | body_ltv_mpc | 0.0782 | 0.4716 | 0.760 | 8 |
| parameter_mismatch | delay_0.40 | body_ltv_mpc | 0.0795 | 0.4774 | 0.832 | 12 |
| parameter_mismatch | tau_0.34 | body_ltv_mpc | 0.0720 | 0.4404 | 0.878 | 0 |
| parameter_mismatch | tau_0.52 | body_ltv_mpc | 0.0809 | 0.4828 | 0.833 | 8 |
| parameter_mismatch | tau_asymmetric | body_ltv_mpc | 0.0809 | 0.4658 | 0.739 | 10 |
