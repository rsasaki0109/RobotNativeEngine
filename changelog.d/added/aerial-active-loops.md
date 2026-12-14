- Example 165 closes loops on purpose over Shibuya: every 150 m flown the
  drone flies back to the earliest view it held in reach and holds it for
  visloc-rs to recognise (`--revisit-after M`), and the city scale asks
  visloc-rs for loops fitted to point-to-ray angles out to 60 m on a
  0.6 m stereo pair. Over 550 m the estimate's error was 0.56 m mean,
  1.26 m max and 0.26 m at the end, against 1.02 / 2.92 / 2.79 m on the
  same mission exploring only. Needs visloc-rs with `--loop-pointwise`.
