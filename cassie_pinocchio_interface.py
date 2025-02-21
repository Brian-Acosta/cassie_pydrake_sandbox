import numpy as np
import pinocchio
import cassie_utils
import constraint_utils


class CassiePinocchioInterface:
    def __init__(self):
        self.urdf = urdf = "urdf/cassie_fixed_spring_conservative.urdf"
        self.plant, self.context = cassie_utils.make_cassie_model(self.urdf)
        self.model, _, _ = pinocchio.buildModelsFromUrdf(
            urdf, package_dirs='urdf', root_joint=pinocchio.JointModelFreeFlyer()
        )
        self._build_permutations(self.model)

    def make_name_to_positions_map(self):
        return {name: i for i, name in enumerate(self.plant.GetPositionNames(add_model_instance_prefix=False, always_add_suffix=False))}

    def make_name_to_velocities_map(self):
        return {name: i for i, name in enumerate(self.plant.GetVelocityNames(add_model_instance_prefix=False, always_add_suffix=False))}

    def _build_permutations(self, pinocchio_model):
        pos_map = self.make_name_to_positions_map()
        vel_map = self.make_name_to_velocities_map()
        self.nq = self.plant.num_positions()
        self.nv = self.plant.num_velocities()

        pos_indices = np.zeros(self.nq, dtype=int)
        vel_indices = np.zeros(self.nv, dtype=int)

        q_idx = 0
        v_idx = 0

        for name_idx in range(1, len(pinocchio_model.names)):
            name = pinocchio_model.names[name_idx]
            if name == "root_joint":
                # Pinocchio's floating base position is (x, y, z, qx,qy,qz,qw)
                # Pinocchio's floating base velocity is (vx,vy,vz,wx,wy,wz)
                # Note that
                # 1. the first element of quaternion is qx instead of qw.
                # 2. the velocity is to be expressed in local frame
                pos_indices[:7] = [4, 5, 6, 1, 2, 3, 0]
                vel_indices[:6] = [3, 4, 5, 0, 1, 2]
                q_idx += 7
                v_idx += 6
            else:
                if name not in pos_map.keys():
                    raise RuntimeError(f"PinocchioPlant::BuildPermutations: {name} was not found in the position map.")

                if name not in vel_map.keys():
                    raise RuntimeError(f"PinocchioPlant::BuildPermutations: {name} was not found in the velocity map.")

                pos_indices[q_idx] = pos_map[name]
                vel_indices[v_idx] = vel_map[name]
                q_idx += 1
                v_idx += 1

        self._qperm_indices_p2d = pos_indices
        self._qperm_indices_d2p = [list(pos_indices).index(i) for i in range(self.nq)]
        self._vperm_indices_p2d = vel_indices
        self._vperm_indices_d2p = [list(vel_indices).index(i) for i in range(self.nv)]

    def map_positions_to_drake(self, q):
        assert(len(q) == self.nq)
        return q[self._qperm_indices_p2d]

    def map_positions_to_pin(self, q):
        assert(len(q) == self.nq)
        return q[self._qperm_indices_d2p]

    def map_velocities_to_drake(self, q_drake, v_pin):
        rot = self.quat_to_rot(q_drake[:4])
        v = v_pin.ravel()
        v[:3] = rot @ v[:3]
        v[3:6] = rot @ v[3:6]
        return v[self._vperm_indices_p2d]

    def map_velocities_to_pin(self, q_drake, v_drake):
        rot = self.quat_to_rot(q_drake[:4]).T
        v = v_drake.ravel()
        v[:3] = rot @ v[:3]
        v[3:6] = rot @ v[3:6]
        return v[self._vperm_indices_p2d]

    def map_vdot_to_pin(self, q_drake, v_drake, vdot_drake):
        rot = self.quat_to_rot(q_drake[:4]).T
        vd = vdot_drake
        offset = -np.cross(v_drake[:3], v_drake[3:6])
        vd[:3] = rot @ vd[:3]
        vd[3:6] = rot @ (vd[3:6] + offset)
        return vd[self._vperm_indices_d2p]

    def map_jacobian_wrt_v_to_drake(self, q_drake, jpin):
        J = jpin[:, self._vperm_indices_p2d]
        rot = self.quat_to_rot(q_drake[:4]).T
        J[:, :3] = J[:, :3] @ rot
        J[:, 3:6] = J[:, 3:6] @ rot
        return J

    @staticmethod
    def quat_to_rot(q):
        """
        Covert a quaternion into a full three-dimensional rotation matrix.

        Input
        :param q: A 4 element array representing the quaternion (w,x,y,z)

        Output
        :return: A 3x3 element matrix representing the full 3D rotation matrix.
                 This rotation matrix converts a point in the local reference
                 frame to a point in the global reference frame.
        """
        # Extract the values from q
        w = q[0]
        y = q[1]
        y = q[2]
        z = q[3]

        # First row of the rotation matrix
        r00 = 2 * (w * w + y * y) - 1
        r01 = 2 * (y * y - w * z)
        r02 = 2 * (y * z + w * y)

        # Second row of the rotation matrix
        r10 = 2 * (y * y + w * z)
        r11 = 2 * (w * w + y * y) - 1
        r12 = 2 * (y * z - w * y)

        # Third row of the rotation matrix
        r20 = 2 * (y * z - w * y)
        r21 = 2 * (y * z + w * y)
        r22 = 2 * (w * w + z * z) - 1

        # 3x3 rotation matrix
        rot_matrix = np.array([[r00, r01, r02],
                               [r10, r11, r12],
                               [r20, r21, r22]])

        return rot_matrix

