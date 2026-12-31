# Humanoid Party for the browser

The games of [example 179](../../examples/179_humanoid_party/README.md) on a phone or a
computer. You ride the snowboard run and jump over the turning bar; the other four are
for watching the hand-made player. The robot is simulated in the browser: Rapier at
1000 to 2000 Hz and whole-body control at 250 to 500 Hz, as in the example.

```bash
web/g1_party/build.sh
python3 -m http.server 8000   # from the repository's root; then open /web/g1_party/
```

**Snowboard**: hold ◀ and ▶ (or the arrow keys) to steer through the gates. The ring on
the snow shows where the board will be when a turn made now begins to show. Before the
second jump the middle button (or space) lights up for about two seconds: press it for
the flip. Without the flip the skill cannot land that jump. **Bar**: press to jump about
0.9 s before the bar comes.

| File | What it does |
|---|---|
| `sim/` | Rust, built to WebAssembly: a match, played by you or the hand-made player, and what is to be drawn |
| `worker.js` | Plays the match in real time, away from the drawing |
| `app.js`, `index.html` | Draws with three.js; controls, score, sound, English and Japanese |
| `rules.js` | Unpacking, ranks and the moment for the flip, tested by `node --test web/g1_party/g1_party.test.mjs` |

In node, on one 2.1 GHz server core, a second of the snowboard run takes about 0.6 s to
compute, and a second of the bar or the race 0.9 to 1.0 s. On a device that is slower
than that, a match runs in slow motion, and the page says so. After a flip the landing
sometimes fails, whatever the player does.
