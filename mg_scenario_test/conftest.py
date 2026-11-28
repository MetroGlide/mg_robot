"""mg_scenario_test の pytest の設定。

sim_tests/ はシミュレータを起動する結合テストで、scenario-test コンテナの依存 (nav2_simple_commander など)
を使う。SCENARIO_SIM を指定したときだけ集め、make test (develop コンテナ) では集めない。
"""
import os

collect_ignore = [] if os.environ.get("SCENARIO_SIM") else ["sim_tests"]
