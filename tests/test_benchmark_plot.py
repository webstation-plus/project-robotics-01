import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from robotics.benchmark import BenchmarkCase, run_case  # noqa: E402
from robotics.benchmark_plot import plot_benchmark  # noqa: E402


def test_plot(tmp_path):
    results = [run_case(BenchmarkCase("open", 5), repeats=2)]
    fig = plot_benchmark(results)
    try:
        assert len(fig.axes) == 4
        assert fig.axes[0].get_xlabel() == "Visited nodes"
        path = tmp_path / "plot.png"
        fig.savefig(path)
        assert path.stat().st_size > 0
    finally:
        plt.close(fig)
