- Learning speed of the Go2 task over seeds 2026-2028, measured on
  2026-11-16: RNE trains 2-5 times as fast as MuJoCo (about 3 on average, the
  runners' CPUs varying), and all three RNE seeds pass a return of 11 where one
  of MuJoCo's does not. The `Go2 determinism probe` workflow shows RNE's rollout
  bit-identical on four runner CPUs (two Intel, two AMD) while torch's matmul,
  and so SB3's training, follows the CPU vendor and torch's thread count.
