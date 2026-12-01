// Convert each mesh file given on the command line to a .glb beside it, using assimp.
#include <assimp/Exporter.hpp>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <cstdio>
#include <string>

int main(int argc, char **argv) {
  int failed = 0;
  for (int i = 1; i < argc; ++i) {
    std::string in = argv[i];
    std::string out = in.substr(0, in.find_last_of('.')) + ".glb";
    Assimp::Importer importer;
    const aiScene *scene = importer.ReadFile(in, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices);
    if (!scene) { std::printf("FAIL read %s: %s\n", in.c_str(), importer.GetErrorString()); ++failed; continue; }
    Assimp::Exporter exporter;
    if (exporter.Export(scene, "glb2", out) != AI_SUCCESS) {
      std::printf("FAIL write %s: %s\n", out.c_str(), exporter.GetErrorString()); ++failed; continue;
    }
    std::printf("ok %s\n", out.c_str());
  }
  return failed;
}
