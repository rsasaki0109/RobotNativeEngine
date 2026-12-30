- `web/legged_sim`: after a fall on the field the quadruped is less often far off. It takes back what speed the
  IMU had added up wrongly also when it stands up without having lain still, and believes a place found by little
  known ground if it may have slid that far. Of 768 falls 11 left it more than 1 m off, not 16, at worst 4 m, not 16 m.
