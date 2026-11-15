import casadi as ca

# Nominal state
p = ca.SX.sym("p", 3)
v = ca.SX.sym("v", 3)
q = ca.SX.sym("q", 4)
bw = ca.SX.sym("bw", 3)
ba = ca.SX.sym("ba", 3)

x = ca.vertcat(p, v, q, bw, ba)  # state vector

# IMU measurements
w_meas = ca.SX.sym("w_meas", 3)
a_meas = ca.SX.sym("a_meas", 3)

u = ca.vertcat(w_meas, a_meas)  # imu measurement

# Parameters
g = ca.SX.sym("g", 3)
dt = ca.SX.sym("dt")
