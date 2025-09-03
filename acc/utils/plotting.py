import matplotlib.pyplot as plt

def save_timeplot(t, y_series, labels, ylabel, title, path):
    fig, ax = plt.subplots(figsize=(9, 4.5))
    for y in y_series:
        ax.plot(t, y)
    ax.set_xlabel("Time [s]")
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(True, which="both", linestyle=":")
    ax.legend(labels, loc="best")
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)
