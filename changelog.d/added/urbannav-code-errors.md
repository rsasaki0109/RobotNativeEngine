- Example 152's `--urbannav` compares the UrbanNav Shinjuku drive's code
  errors with the ray tracer's: `urbannav.py` writes each satellite's code
  single difference to the dataset's base station less the true ranges,
  and the satellite directions are now taken at the time the receiver
  measured. Line-of-sight signals are within 1.3 m for 90 % of
  satellite-epochs; NLOS delays correlate 0.54 with the predicted ones
  (median difference 6.8 m), the model's reflections running long (35 m
  against 22 m) and its diffraction short.
