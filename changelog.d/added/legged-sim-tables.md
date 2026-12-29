- The quadruped with an arm takes things from low tables in the legged robot simulator (`tables` in the options, or **Things on low tables** on the page).
  It is not told that a thing is on one: it notices on its own map, goes round to where its arm reaches, looks from above and brings the
  thing down to the floor, also when tidying up. `web/bridge/fetch_nav.py` does the same, and eight new evaluation tasks score it.
