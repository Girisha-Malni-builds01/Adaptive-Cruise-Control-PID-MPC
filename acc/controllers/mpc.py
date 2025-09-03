import numpy as np
import cvxpy as cp

class ACC_MPC:
    """Linear MPC for ACC with spacing policy and soft safety constraint."""
    def __init__(self, A, B, dt=0.1, N=20, s0=5.0, T=1.5,
                 q_e=5.0, q_v=0.5, r_du=0.2, u_min=-6.0, u_max=3.0, v_min=0.0, v_max=55.0, slack_weight=200.0):
        self.A = A
        self.B = B
        self.dt = dt
        self.N = N
        self.s0 = s0
        self.T = T
        self.q_e = q_e
        self.q_v = q_v
        self.r_du = r_du
        self.u_min = u_min
        self.u_max = u_max
        self.v_min = v_min
        self.v_max = v_max
        self.slack_weight = slack_weight

        self.x = cp.Variable((2, N+1))
        self.u = cp.Variable(N)
        self.du = cp.Variable(N)
        self.slack = cp.Variable(N, nonneg=True)

        self.x0 = cp.Parameter(2)
        self.v_ref = cp.Parameter(N)
        self.p_lead = cp.Parameter(N+1)
        self.v_lead = cp.Parameter(N+1)

        self._prob = None
        self._build_problem()

    def _build_problem(self):
        A, B = self.A, self.B.flatten()
        constraints = []
        cost = 0
        constraints += [self.x[:,0] == self.x0]
        for k in range(self.N):
            constraints += [self.x[:,k+1] == A @ self.x[:,k] + B * self.u[k]]
            constraints += [self.u[k] >= self.u_min, self.u[k] <= self.u_max]
            constraints += [self.x[1,k+1] >= self.v_min, self.x[1,k+1] <= self.v_max]
            s_gap = (self.p_lead[k] - self.x[0,k])
            e = s_gap - (self.s0 + self.T * self.x[1,k])
            constraints += [s_gap + self.slack[k] >= self.s0]
            if k == 0:
                constraints += [self.du[k] == self.u[k]]
            else:
                constraints += [self.du[k] == self.u[k] - self.u[k-1]]
            cost += self.q_e * cp.square(e) + self.q_v * cp.square(self.v_ref[k] - self.x[1,k]) + self.r_du * cp.square(self.du[k]) + self.slack_weight * self.slack[k]
        self._prob = cp.Problem(cp.Minimize(cost), constraints)

    def solve(self, x0, p_lead_traj, v_lead_traj, v_ref_traj):
        self.x0.value = np.asarray(x0).reshape(2,)
        self.p_lead.value = np.asarray(p_lead_traj).reshape(self.N+1,)
        self.v_lead.value = np.asarray(v_lead_traj).reshape(self.N+1,)
        self.v_ref.value = np.asarray(v_ref_traj).reshape(self.N,)
        try:
            self._prob.solve(solver=cp.OSQP, warm_start=True, verbose=False)
        except Exception:
            self._prob.solve(warm_start=True, verbose=False)
        if self.u.value is None:
            return 0.0
        return float(self.u.value[0])
