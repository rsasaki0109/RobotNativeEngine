- `tools/aerial_joint_graph.py` trusts headings as far as they were measured to
  hold: a turn per keyframe step to 0.01 degrees (was 0.1), a meeting to 0.07 m
  and 0.1 degrees (was 0.15 m and 1.5 degrees). Over six stored flights the
  mean path error went from 0.16 to 0.13 m, and a spoilt meeting does less harm.
