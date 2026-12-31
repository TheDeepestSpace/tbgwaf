#pragma once

#include "gfx/FigureSkin.h"
#include "gfx/Shader.h"

namespace gfx {

// Common GLES3/WebGL2 vertex inputs and skinning for scene and gallery passes.
std::string FigureVertexShader(const char* source);
std::string RigidVertexShader(const char* source);

class FigureMesh {
 public:
  void Init();
  void Destroy();
  void Draw(const Shader& shader, const BoneMatrices& world, bool wire = false) const;

 private:
  GLuint vao_ = 0;
  GLuint vertices_ = 0;
  GLuint indices_ = 0;
  GLsizei solidCount_ = 0;
  GLsizei wireCount_ = 0;
};

}  // namespace gfx
