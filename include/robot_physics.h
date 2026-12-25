#ifndef ROBOT_PHYSICS_H
#define ROBOT_PHYSICS_H

/* GA12-N20 1500 RPM drivetrain. See docs/modeling/MODEL_SPEC.md, sections
 * 1 and 9 for the measurement conditions and per-wheel model coefficients.
 * Use the modelling mass for dynamics. Reweigh after changing the battery. */
#define ROBOT_MEASURED_MASS_G   119.0f
#define ROBOT_MODEL_MASS_KG     0.120f
#define MOTOR_GEAR_RATIO        9.6f   /* rotor revolutions per wheel revolution */
#define WHEEL_DIAMETER_MM       33.55f
#define WHEEL_BASE_MM           84.0f  /* lateral wheel centre spacing */
#define ENCODER_PPR             269    /* decoded counts per wheel revolution */

#endif /* ROBOT_PHYSICS_H */
