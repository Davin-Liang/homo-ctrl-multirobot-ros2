# LTV-MPC experiment summary

| Group | Case | Controller | Position MAE (m) | Yaw RMS (rad) | Solve mean (ms) | Fallbacks |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| circle_fixed_heading | nominal | map_baseline | 0.0809 | 0.0826 | 0.687 | 0 |
| circle_fixed_heading | nominal | body_ltv_mpc | 0.0763 | 0.0881 | 0.688 | 0 |
| circle_tangent_heading | nominal | map_baseline | 0.1167 | 0.4578 | 0.734 | 0 |
| circle_tangent_heading | nominal | body_ltv_mpc | 0.0759 | 0.4577 | 0.713 | 0 |
| constraint_validation | inactive | body_ltv_mpc | 0.0001 | 0.0000 | 0.440 | 0 |
| constraint_validation | command_saturation | body_ltv_mpc | 0.3017 | 0.0902 | 1.827 | 0 |
| constraint_validation | rate_active | body_ltv_mpc | 0.1087 | 0.0959 | 1.476 | 0 |
| constraint_validation | history_infeasible | body_ltv_mpc | 1.2741 | 1.8612 | 3.039 | 27 |
