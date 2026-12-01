// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Fixed female source visual geometry only; transform interpretation is explicit.
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/config.h>
#include <assimp/scene.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <cmath>
int main(int argc, char **argv)
{
  if(argc != 3) {
    return 2;
  }
  Assimp::Importer importer;
  importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
  const auto *s = importer.ReadFile(argv[1],
    aiProcess_Triangulate | aiProcess_PreTransformVertices);if(!s) {
    std::cerr << importer.GetErrorString();return 2;
  }
  double r = 0, lo[3] = {1e99, 1e99, 1e99}, hi[3] = {-1e99, -1e99, -1e99};
  size_t vertices = 0, triangles = 0;double cr = cos(.04), sr = sin(.04);for(unsigned i = 0;
    i < s->mNumMeshes; i++) {
    auto *m = s->mMeshes[i];triangles += m->mNumFaces;
    for(unsigned j = 0; j < m->mNumVertices; j++) {
      auto p = m->mVertices[j];double a[3] = {p.x, cr *p.y - sr * p.z, sr *p.y + cr * p.z + .02};
      for(int k = 0; k < 3; k++) {
        lo[k] = std::min(lo[k], a[k]);hi[k] = std::max(hi[k], a[k]);
      }
      r = std::max(r, std::hypot(a[0], a[1]));vertices++;
    }
  }
  nlohmann::json out = {{"ignore_collada_up_direction", true}, {"vertices", vertices},
    {"triangles", triangles}, {"bbox", {{lo[0], lo[1], lo[2]}, {hi[0], hi[1], hi[2]}}},
    {"max_xy_radius", r}};std::ofstream(argv[2]) << out.dump(2) << '\n';
  std::cout << out.dump(2) << '\n';
}
