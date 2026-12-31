# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.0809 | 0.0826 | 0.638 | 0 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.0763 | 0.0881 | 0.689 | 0 |
| circle_tangent_heading | nominal | map_baseline | 0.1167 | 0.4578 | 0.715 | 0 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.732 | 0 |
| horizon_comparison | N20 | map_baseline | 0.1167 | 0.4578 | 0.699 | 0 |
| horizon_comparison | N20 | body_ltv_mpc | 0.0759 | 0.4577 | 0.728 | 0 |
| horizon_comparison | N30 | map_baseline | 0.1221 | 0.4577 | 1.839 | 0 |
| horizon_comparison | N30 | body_ltv_mpc | 0.0749 | 0.4577 | 1.800 | 0 |
| horizon_comparison | N40 | map_baseline | 0.1265 | 0.4577 | 4.075 | 0 |
| horizon_comparison | N40 | body_ltv_mpc | 0.0744 | 0.4577 | 3.216 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.0763 | 0.0881 | 0.683 | 0 |
| parameter_mismatch | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.763 | 0 |
| parameter_mismatch | delay_0.30 | body_ltv_mpc | 0.0732 | 0.4460 | 0.731 | 0 |
| parameter_mismatch | delay_0.375 | body_ltv_mpc | 0.0782 | 0.4716 | 0.726 | 8 |
| parameter_mismatch | delay_0.40 | body_ltv_mpc | 0.0795 | 0.4774 | 0.723 | 12 |
| parameter_mismatch | tau_0.34 | body_ltv_mpc | 0.0720 | 0.4404 | 0.685 | 0 |
| parameter_mismatch | tau_0.52 | body_ltv_mpc | 0.0809 | 0.4828 | 0.702 | 8 |
| parameter_mismatch | tau_asymmetric | body_ltv_mpc | 0.0809 | 0.4658 | 0.714 | 10 |
