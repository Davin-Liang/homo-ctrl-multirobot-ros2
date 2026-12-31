# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.0809 | 0.0826 | 0.653 | 0 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.0763 | 0.0881 | 0.667 | 0 |
| circle_tangent_heading | nominal | map_baseline | 0.1167 | 0.4578 | 0.684 | 0 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.697 | 0 |
| horizon_comparison | N20 | map_baseline | 0.1167 | 0.4578 | 0.670 | 0 |
| horizon_comparison | N20 | body_ltv_mpc | 0.0759 | 0.4577 | 0.701 | 0 |
| horizon_comparison | N30 | map_baseline | 0.1221 | 0.4577 | 1.942 | 0 |
| horizon_comparison | N30 | body_ltv_mpc | 0.0749 | 0.4577 | 1.936 | 0 |
| horizon_comparison | N40 | map_baseline | 0.1265 | 0.4577 | 4.028 | 0 |
| horizon_comparison | N40 | body_ltv_mpc | 0.0744 | 0.4577 | 3.507 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.0763 | 0.0881 | 0.690 | 0 |
| constraint_validation | command_saturation | body_ltv_mpc | 0.3017 | 0.0902 | 1.931 | 0 |
| constraint_validation | rate_active | body_ltv_mpc | 0.1087 | 0.0959 | 1.646 | 0 |
| constraint_validation | history_infeasible | body_ltv_mpc | 1.1625 | 0.3614 | 1.954 | 29 |
| parameter_mismatch | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.782 | 0 |
| parameter_mismatch | delay_0.30 | body_ltv_mpc | 0.0732 | 0.4460 | 0.790 | 0 |
| parameter_mismatch | delay_0.375 | body_ltv_mpc | 0.0782 | 0.4716 | 0.750 | 8 |
| parameter_mismatch | delay_0.40 | body_ltv_mpc | 0.0795 | 0.4774 | 0.782 | 12 |
| parameter_mismatch | tau_0.34 | body_ltv_mpc | 0.0720 | 0.4404 | 0.696 | 0 |
| parameter_mismatch | tau_0.52 | body_ltv_mpc | 0.0809 | 0.4828 | 0.716 | 8 |
| parameter_mismatch | tau_asymmetric | body_ltv_mpc | 0.0809 | 0.4658 | 0.735 | 10 |
