import pandas as pd
import matplotlib.pyplot as plt

files = ["astar.csv", "dlite.csv"]
labels = ["A*", "D* Lite"]
colors = ["tab:blue", "tab:orange"]

for file, label, color in zip(files, labels, colors):
    data = pd.read_csv(file)

    x = data.iloc[:, 2]  # third column
    y = data.iloc[:, 1]  # second column

    # Sort by x so the line runs from left to right
    points = pd.DataFrame({"x": x, "y": y}).dropna().sort_values("x")

    plt.plot(points["x"], points["y"], linestyle="None", marker="o", color=color, label=label)

plt.xlabel("Replans")
plt.ylabel("Nodes Expanded")
plt.title("Comparison of Graph Search Algorithms")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.savefig("comparison.png", dpi=300, bbox_inches="tight")
