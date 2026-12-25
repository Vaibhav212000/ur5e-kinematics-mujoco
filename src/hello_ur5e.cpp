#include <iostream>
#include <mujoco/mujoco.h>

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cout << "usage: " << argv[0] << " path/to/scene.xml\n";
    return 1;
  }

  // 1. Load the model (fixed robot description) from the XML file
  char error[1000] = "";
  mjModel* m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {
    std::cout << "Could not load model: " << error << "\n";
    return 1;
  }

  // 2. Create the data (changing state: joint angles, positions...)
  mjData* d = mj_makeData(m);

  // 3. Model sizes
  std::cout << "nq (position values)    = " << m->nq << "\n";
  std::cout << "nv (degrees of freedom) = " << m->nv << "\n";
  std::cout << "nu (actuators)          = " << m->nu << "\n";

  // 4. Joint names
  for (int j = 0; j < m->njnt; ++j) {
    std::cout << "joint " << j << ": " << mj_id2name(m, mjOBJ_JOINT, j) << "\n";
  }

  // 5. Go to the "home" pose and run MuJoCo's forward kinematics
  int key = mj_name2id(m, mjOBJ_KEY, "home");
  if (key < 0) { std::cout << "keyframe 'home' not found\n"; return 1; }
  mj_resetDataKeyframe(m, d, key);
  mj_kinematics(m, d);

  // 6. Tool point position in world frame (metres)
  int site = mj_name2id(m, mjOBJ_SITE, "attachment_site");
  if (site < 0) { std::cout << "site 'attachment_site' not found\n"; return 1; }
  const mjtNum* p = d->site_xpos + 3 * site;
  std::cout << "tool position (home pose): x=" << p[0]
            << " y=" << p[1] << " z=" << p[2] << "\n";

  // 7. Free memory
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
