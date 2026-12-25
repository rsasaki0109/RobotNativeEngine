- `web/robot_sim`: the robot tells things apart by how they look and how large they are, not by an exact
  colour. Its cameras see markings, light, the lamps' tint and noise; every image says how
  likely each kind is, and what the images say adds up over time, so a mistake from afar is put
  right from nearer by. The page shows what it has recognised, and how surely.
- `web/robot_sim`: the household things look like what they are: a tin with a label, a bottle with a
  cap, open cups, a tennis ball, a sponge with its scourer. They are drawn without any files.
- `web/bridge`: a program for `robot_sim`'s arm gets the labels of RNE's detector with the images
  (`depth_label`, `hand_label`).
