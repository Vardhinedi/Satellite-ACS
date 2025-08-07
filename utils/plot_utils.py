import matplotlib.pyplot as plt

def plot_attitude_comparison(time_rw, att_rw, time_mtq, att_mtq):
    plt.figure(figsize=(10, 5))
    plt.plot(time_rw, att_rw, label='Reaction Wheel', linewidth=2)
    plt.plot(time_mtq, att_mtq, label='Magnetorquer', linewidth=2, linestyle='--')

    plt.axhline(10, color='gray', linestyle=':', label='Target (10°)')
    plt.title('Attitude Control: Reaction Wheel vs Magnetorquer')
    plt.xlabel('Time (s)')
    plt.ylabel('Attitude (degrees)')
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.show()
