# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.0809 | 0.0826 | 0.687 | 0 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.0763 | 0.0881 | 0.695 | 0 |
| circle_tangent_heading | nominal | map_baseline | 0.1167 | 0.4578 | 0.667 | 0 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.744 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.0763 | 0.0881 | 0.676 | 0 |
| constraint_validation | command_saturation | body_ltv_mpc | 0.3017 | 0.0902 | 1.843 | 0 |
| constraint_validation | rate_active | body_ltv_mpc | 0.1087 | 0.0959 | 1.564 | 0 |
| constraint_validation | history_infeasible | body_ltv_mpc | 1.1625 | 0.3614 | 1.913 | 29 |
