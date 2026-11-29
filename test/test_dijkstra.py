import ast
import runpy
import unittest
from pathlib import Path

project_dir = Path(__file__).resolve().parent.parent
graph_data = runpy.run_path(str(project_dir / "graph_gen.py"))
planner_source = (project_dir / "planning.py").read_text(encoding="utf-8")
planner_ast = ast.parse(planner_source)
planning_node = next(
    node for node in planner_ast.body
    if isinstance(node, ast.ClassDef) and node.name == "Planning"
)
planning_module = ast.Module(body=[planning_node], type_ignores=[])
planning_namespace = {"tag_map": graph_data["tag_map"]}
exec(compile(ast.fix_missing_locations(planning_module), "planning.py", "exec"), planning_namespace)
planning = planning_namespace["Planning"]()

class DijkstraTests(unittest.TestCase):
    def assert_path(self, start, goal, expected_path, expected_actions):
        path = planning.find_path(start, goal)
        actions = planning.generate_actions(path)
        print(f"{start} -> {goal} | path={path} | actions={actions}")
        self.assertEqual(path, expected_path)
        self.assertEqual(actions, expected_actions)

    def test_finds_weighted_route(self):
        self.assert_path(
            2,
            12,
            [2, 3, 112, 12],
            [(1, 3, 0.217), (-1, 112, 0.375), (-1, 12, 0.437)]
        )

    def test_start_is_goal(self):
        self.assert_path(2, 2, [2], [])

    def test_unknown_tag_returns_empty_path(self):
        self.assert_path(999, 12, [], [])

    def test_left_and_crossing_sides(self):
        self.assert_path(18, 134, [18, 134], [(1, 134, 0.285)])
        self.assert_path(18, 132, [18, 132], [(0, 132, 0.245)])


if __name__ == "__main__":
    unittest.main()
