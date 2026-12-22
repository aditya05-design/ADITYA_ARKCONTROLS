Aerial Robotics Kharagpur (ARK) — Controls Subsystem Selection Tasks

This repository contains my MATLAB implementations, simulation plots, recordings, and technical documentation for the ARK Controls Subsystem selection tasks.

Repository Structure

• Task_1_LQR_Video/ — Video explanation covering Linear Quadratic Regulator (LQR) state-space formulation (ẋ = Ax + Bu), quadratic cost minimization (\(J = \int (x^T Q x + u^T R u)\,dt\)), and Q vs. R tuning trade-offs.
• Task_2.1_1D_Altitude/ — 1D quadcopter altitude hold controller using discrete PID feedback paired with gravity feedforward (mg).
• Task_2.2_2D_Trajectory/ — 2D cascaded PD + feedforward trajectory tracking controller in the XZ plane for circular and diamond-shaped paths.
• Task_3.1_2D_Interception/ — 2D autonomous target interception comparing Pure Pursuit and Predictive Guidance under acceleration and velocity capture constraints.
• Task_3.2_3D_Trajectory/ — 12-state 3D quadcopter cascaded PID controller tracking 3D Figure-8 and Spiral trajectories.
• Task_4_LQR_Tuning/ — Discrete-time LQR controller (TASK3.m) tuned within a trace(Q) ≤ 8 budget to navigate Route 4 (Low detour) safely through maze walls under wind disturbances.
• Task_5_Literature_Review/ — Comparative literature review analyzing PID, Cascaded Control, LQR, Pure Pursuit, Predictive Guidance, and Proportional Navigation.

Key Simulation Results


Task	Controller / Guidance Method	Key Parameters & Tuning	Achieved Performance
Task 2.1 (1D Altitude)
	PID + Gravity Feedforward	\(K_p = 15,\; K_i = 0.1,\; K_d = 9\)	Settled cleanly at 5.00 m in ~2.0 s with zero overshoot
Task 2.2 (2D Trajectory)
	Cascaded PD + Feedforward	\(K_{p,\theta} = 300,\; K_{d,\theta} = 30\); \(K_{p,\text{pos}} = 18,\; K_{d,\text{pos}} = 12\)	Smooth tracking across both Circle and Diamond paths
Task 3.1 (2D Interception)
	Predictive Guidance vs. Pure Pursuit	\(K_p = 3.5,\; K_d = 3.0\); \(t_{\text{go}}\) lead kinematics	Predictive: 3.94 s (0.128 m)
Pure Pursuit: 5.62 s (0.123 m)
Task 3.2 (3D Trajectory)
	3D Cascaded PID + Tilt Compensation	\(K_{p,\text{pos}} = [15; 15; 18],\; K_{i,\text{pos}} = [0.4; 0.4; 0.5],\; K_{d,\text{pos}} = [7; 7; 8]\)	Accurate 3D tracking on Figure-8 (RMSE ≈ 0.51 m) and Spiral paths
Task 4 (LQR Tuning)
	Discrete LQR (dlqr)	\(Q = \text{diag}([3.2, 4.4, 0.2, 0.2]),\; R = I_2\)	Route 4 Feasible (Cost J = 50.74, min clearance 0.369 > 0.30)

Key Simulation ResultsExport to Sheets

Tools Used

• MATLAB R2026b & Control System Toolbox (dlqr)
