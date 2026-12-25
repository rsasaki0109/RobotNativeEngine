- COLLADA `.dae` meshes load like STL, OBJ and glTF, with their colours, diffuse
  textures, node transforms and unit, so most ROS robot descriptions work without
  converting files. `rne-asset new` and `add-environment` copy the textures along
  and turn `.dae` collision meshes into STL.
