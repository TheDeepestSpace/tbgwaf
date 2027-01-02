#include "gfx/FigureMesh.h"

#include <cstddef>

#include "gfx/Mesh.h"

namespace gfx {

// Keep the static world and FOV depth maps free of palette reads and
// extra vertex attributes. Large cities submit millions of rigid vertices.
std::string RigidVertexShader(const char* source) {
  return std::string(R"(#version 300 es
vec4 SkinPosition(vec3 position) { return vec4(position, 1.0); }
void SkinVertex(inout vec4 p, inout vec3 n) {}
)") + source;
}

std::string FigureVertexShader(const char* source) {
  // Locations 0..9 belong to the static lit meshes. A uniform branch keeps
  // the same lighting, shadow coordinates and AO outputs for both paths.
  return "#version 300 es\nuniform mat4 uBones[" + std::to_string(BoneCount) + R"(];
uniform bool uSkinned;
layout(location = 10) in vec2 aBones;
layout(location = 11) in vec2 aWeights;
mat4 SkinMatrix() {
  return uBones[int(aBones.x)] * aWeights.x + uBones[int(aBones.y)] * aWeights.y;
}
vec4 SkinPosition(vec3 position) {
  vec4 p = vec4(position, 1.0);
  if (uSkinned) p = SkinMatrix() * p;
  return p;
}
void SkinVertex(inout vec4 p, inout vec3 n) {
  if (uSkinned) {
    mat4 skin = SkinMatrix();
    p = skin * p;
    n = mat3(skin) * n;
  }
}
)" + source;
}

void FigureMesh::Init() {
  const FigureSkin& skin = GetFigureSkin();
  glGenVertexArrays(1, &vao_);
  glBindVertexArray(vao_);
  glGenBuffers(1, &vertices_);
  glBindBuffer(GL_ARRAY_BUFFER, vertices_);
  glBufferData(GL_ARRAY_BUFFER, skin.vertices.size() * sizeof(SkinVertex),
               skin.vertices.data(), GL_STATIC_DRAW);
  auto attribute = [](GLuint slot, int n, GLenum type, size_t offset) {
    glEnableVertexAttribArray(slot);
    glVertexAttribPointer(slot, n, type, GL_FALSE, sizeof(SkinVertex),
                          reinterpret_cast<const void*>(offset));
  };
  attribute(0, 3, GL_FLOAT, offsetof(SkinVertex, position));
  attribute(1, 3, GL_FLOAT, offsetof(SkinVertex, normal));
  attribute(10, 2, GL_UNSIGNED_BYTE, offsetof(SkinVertex, bones));
  attribute(11, 2, GL_FLOAT, offsetof(SkinVertex, weights));
  glGenBuffers(1, &indices_);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, indices_);
  solidCount_ = static_cast<GLsizei>(skin.triangles.size());
  wireCount_ = static_cast<GLsizei>(skin.wire.size());
  auto indices = skin.triangles;
  indices.insert(indices.end(), skin.wire.begin(), skin.wire.end());
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(uint16_t),
               indices.data(), GL_STATIC_DRAW);
  glBindVertexArray(0);
}

void FigureMesh::Draw(const Shader& shader, const BoneMatrices& world, bool wire) const {
  const BoneMatrices palette = SkinMatrices(world);
  glUniformMatrix4fv(glGetUniformLocation(shader.Program(), "uBones[0]"), BoneCount,
                     GL_FALSE, &palette[0][0][0]);
  shader.SetInt("uSkinned", 1);
  glBindVertexArray(vao_);
  const auto count = wire ? wireCount_ : solidCount_;
  const size_t offset = wire ? solidCount_ * sizeof(uint16_t) : 0;
  glDrawElements(wire ? GL_LINES : GL_TRIANGLES, count, GL_UNSIGNED_SHORT,
                 reinterpret_cast<const void*>(offset));
  RecordDraw(count, wire ? 0 : count / 3);
  glBindVertexArray(0);
  shader.SetInt("uSkinned", 0);
}

void FigureMesh::Destroy() {
  glDeleteBuffers(1, &indices_);
  glDeleteBuffers(1, &vertices_);
  glDeleteVertexArrays(1, &vao_);
  indices_ = vertices_ = vao_ = 0;
}

}  // namespace gfx
