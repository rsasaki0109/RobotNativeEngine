- `rne-asset run --frontend-port`: a status, image or point cloud is no longer
  lost when the connection's writer holds the queue at that moment. A paused
  run stepped once never sent it again, so a client could wait for it forever.
