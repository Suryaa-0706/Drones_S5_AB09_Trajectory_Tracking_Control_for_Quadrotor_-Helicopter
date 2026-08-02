import matplotlib.pyplot as plt
import numpy as np
from quadrotor.utils import History


class Visualizer:
    @staticmethod
    def plot_trajectory(history: History) -> None:
        pos = history.as_array("position")
        pref = history.as_array("position_ref")
        t = np.array(history.time)

        fig = plt.figure(figsize=(12, 5))
        ax3d = fig.add_subplot(1, 2, 1, projection="3d")
        ax3d.plot(pref[:, 0], pref[:, 1], pref[:, 2], "r--", label="Reference")
        ax3d.plot(pos[:, 0], pos[:, 1], pos[:, 2], "b", label="Tracked")
        ax3d.set_title("3D trajectory")
        ax3d.set_xlabel("x [m]")
        ax3d.set_ylabel("y [m]")
        ax3d.set_zlabel("z [m]")
        ax3d.legend()

        ax_err = fig.add_subplot(1, 2, 2)
        err = np.linalg.norm(pos - pref, axis=1)
        ax_err.plot(t, err, "k")
        ax_err.set_title("Position tracking error norm")
        ax_err.set_xlabel("time [s]")
        ax_err.set_ylabel("|e_p| [m]")
        ax_err.grid(True)

        plt.tight_layout()
        plt.show()
