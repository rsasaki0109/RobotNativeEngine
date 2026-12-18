- Example 165 `--meet`: after each correction a drone moves the frames it
  kept for the others to where its pose graph now puts them (visloc-rs
  `W`), so a later meeting no longer passes on the drift those frames had
  when they were kept.
