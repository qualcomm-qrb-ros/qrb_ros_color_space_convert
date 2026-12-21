// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_colorspace_convert_lib/colorspace_convert.hpp"

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstring>
#include <iostream>

namespace qrb::colorspace_convert_lib
{

#ifndef USE_OPENCV_BACKEND
// eglCreateImageKHR, eglDestroyImageKHR and glEGLImageTargetTexture2DOES are extension entry
// points, not core ones. The glvnd libEGL / libGLESv2 dispatch libraries do not export them, so
// linking them directly makes dlopen() of this library fail with "undefined symbol". Resolve them
// at runtime through eglGetProcAddress instead.
static EGLImageKHR create_image_khr(
    EGLDisplay dpy, EGLContext ctx, EGLenum target, EGLClientBuffer buffer, const EGLint * attribs)
{
  static const PFNEGLCREATEIMAGEKHRPROC fn =
      reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
  if (fn == nullptr) {
    std::cerr << "eglCreateImageKHR is not available" << std::endl;
    return EGL_NO_IMAGE_KHR;
  }
  return fn(dpy, ctx, target, buffer, attribs);
}

static void destroy_image_khr(EGLDisplay dpy, EGLImageKHR image)
{
  static const PFNEGLDESTROYIMAGEKHRPROC fn =
      reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
  if (fn == nullptr) {
    std::cerr << "eglDestroyImageKHR is not available" << std::endl;
    return;
  }
  fn(dpy, image);
}

static void image_target_texture_2d_oes(GLenum target, GLeglImageOES image)
{
  static const PFNGLEGLIMAGETARGETTEXTURE2DOESPROC fn =
      reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
          eglGetProcAddress("glEGLImageTargetTexture2DOES"));
  if (fn == nullptr) {
    std::cerr << "glEGLImageTargetTexture2DOES is not available" << std::endl;
    return;
  }
  fn(target, image);
}
#endif

ConvertAccelerator::~ConvertAccelerator()
{
#ifndef USE_OPENCV_BACKEND
  if (initialized_) {
    egl_deinit();
  }
#endif
}

#ifdef USE_OPENCV_BACKEND

static bool dmabuf_sync(int fd, bool start)
{
  struct dma_buf_sync sync = { 0 };
  sync.flags = DMA_BUF_SYNC_RW | (start ? DMA_BUF_SYNC_START : DMA_BUF_SYNC_END);
  return ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) == 0;
}

// OpenCV implementation - uses DMA_BUF file descriptors directly
bool ConvertAccelerator::nv12_to_rgb8_opencv(int in_fd, int out_fd, int width, int height)
{
  size_t in_size = width * height * 3 / 2;
  size_t out_size = width * height * 3;

  void * in_addr = mmap(NULL, in_size, PROT_READ | PROT_WRITE, MAP_SHARED, in_fd, 0);
  if (in_addr == MAP_FAILED) {
    std::cerr << "Input dmabuf mmap failed" << std::endl;
    return false;
  }

  if (!dmabuf_sync(in_fd, true)) {
    std::cerr << "Input dmabuf sync start failed" << std::endl;
    munmap(in_addr, in_size);
    return false;
  }

  void * out_addr = mmap(NULL, out_size, PROT_READ | PROT_WRITE, MAP_SHARED, out_fd, 0);
  if (out_addr == MAP_FAILED) {
    std::cerr << "Output dmabuf mmap failed" << std::endl;
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    return false;
  }

  if (!dmabuf_sync(out_fd, true)) {
    std::cerr << "Output dmabuf sync start failed" << std::endl;
    munmap(out_addr, out_size);
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    return false;
  }

  try {
    // Create OpenCV Mat for NV12 input (Y plane + UV plane)
    cv::Mat yuv420_image(height + height / 2, width, CV_8UC1, (char *)in_addr);

    // Create OpenCV Mat for RGB8 output
    cv::Mat rgb_image(height, width, CV_8UC3, (char *)out_addr);

    // Convert NV12 to RGB
    cv::cvtColor(yuv420_image, rgb_image, cv::COLOR_YUV2RGB_NV12);

    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    dmabuf_sync(out_fd, false);
    munmap(out_addr, out_size);

    return true;
  } catch (const cv::Exception & e) {
    std::cerr << "OpenCV error in NV12 to RGB8 conversion: " << e.what() << std::endl;
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    dmabuf_sync(out_fd, false);
    munmap(out_addr, out_size);
    return false;
  }
}

bool ConvertAccelerator::rgb8_to_nv12_opencv(int in_fd, int out_fd, int width, int height)
{
  size_t in_size = width * height * 3;
  size_t out_size = width * height * 3 / 2;

  void * in_addr = mmap(NULL, in_size, PROT_READ | PROT_WRITE, MAP_SHARED, in_fd, 0);
  if (in_addr == MAP_FAILED) {
    std::cerr << "Input dmabuf mmap failed" << std::endl;
    return false;
  }

  if (!dmabuf_sync(in_fd, true)) {
    std::cerr << "Input dmabuf sync start failed" << std::endl;
    munmap(in_addr, in_size);
    return false;
  }

  void * out_addr = mmap(NULL, out_size, PROT_READ | PROT_WRITE, MAP_SHARED, out_fd, 0);
  if (out_addr == MAP_FAILED) {
    std::cerr << "Output dmabuf mmap failed" << std::endl;
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    return false;
  }

  if (!dmabuf_sync(out_fd, true)) {
    std::cerr << "Output dmabuf sync start failed" << std::endl;
    munmap(out_addr, out_size);
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    return false;
  }

  try {
    // Create OpenCV Mat for RGB8 input
    cv::Mat rgb_image(height, width, CV_8UC3, (char *)in_addr);

    // Convert RGB to YUV420 first
    cv::Mat yuv_i420;
    cv::cvtColor(rgb_image, yuv_i420, cv::COLOR_RGB2YUV_I420);

    // Now we need to convert I420 (YUV420P) to NV12 format
    // I420 format: Y plane + U plane + V plane (planar)
    // NV12 format: Y plane + interleaved UV plane

    uint8_t * nv12_data = (uint8_t *)out_addr;
    uint8_t * i420_data = yuv_i420.data;

    int y_size = width * height;
    int uv_size = width * height / 4;

    // Copy Y plane directly
    memcpy(nv12_data, i420_data, y_size);

    // Interleave U and V planes to create UV plane for NV12
    uint8_t * u_plane = i420_data + y_size;
    uint8_t * v_plane = i420_data + y_size + uv_size;
    uint8_t * uv_plane = nv12_data + y_size;

    for (int i = 0; i < uv_size; i++) {
      uv_plane[i * 2] = u_plane[i];      // U
      uv_plane[i * 2 + 1] = v_plane[i];  // V
    }

    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    dmabuf_sync(out_fd, false);
    munmap(out_addr, out_size);

    return true;
  } catch (const cv::Exception & e) {
    std::cerr << "OpenCV error in RGB8 to NV12 conversion: " << e.what() << std::endl;
    dmabuf_sync(in_fd, false);
    munmap(in_addr, in_size);
    dmabuf_sync(out_fd, false);
    munmap(out_addr, out_size);
    return false;
  }
}

#endif

#ifndef USE_OPENCV_BACKEND

// OpenGL ES implementation - only available when OpenCV backend is not enabled
bool ConvertAccelerator::nv12_to_rgb8_opengles(int in_fd, int out_fd, int width, int height)
{
  if (!initialized_ && !egl_init()) {
    std::cerr << "EGL init failed" << std::endl;
    return false;
  }

  static const char * vertex_shader = R"(
    #version 320 es
    precision highp float;

    layout (location = 0) in vec2 v_position;
    layout (location = 1) in vec2 in_uv;

    out vec2 uv;

    void main()
    {
      gl_Position = vec4(v_position, 0.0, 1.0);
      uv = in_uv;
    }
    )";

  static const char * fragment_shader = R"(
    #version 320 es
    #extension GL_OES_EGL_image_external_essl3 : require

    precision highp float;
    uniform samplerExternalOES ext_tex;

    in vec2 uv;
    out vec4 color;

    void main()
    {
      color = texture(ext_tex, uv);
    }
    )";

  GLuint framebuffer;
  GLuint textures[2];
  GL(glGenFramebuffers(1, &framebuffer));
  GL(glGenTextures(2, textures));

  // set input texture
  // clang-format off
  EGLint in_attribs[32] = {
    EGL_WIDTH, width,
    EGL_HEIGHT, height,
    EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_NV12,
    EGL_DMA_BUF_PLANE0_FD_EXT, in_fd,
    EGL_DMA_BUF_PLANE0_PITCH_EXT, width,
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
    EGL_DMA_BUF_PLANE1_PITCH_EXT, width,
    EGL_DMA_BUF_PLANE1_OFFSET_EXT, width * height,
    EGL_NONE
  };
  // clang-format on
  auto src_img = create_image_khr(display_, context_, EGL_LINUX_DMA_BUF_EXT, NULL, in_attribs);
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[0]));
  GL(image_target_texture_2d_oes(GL_TEXTURE_EXTERNAL_OES, src_img));

  // set output texture
  // clang-format off
  EGLint out_attribs[32] = {
    EGL_WIDTH, width,
    EGL_HEIGHT, height,
    EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_BGR888,  // for external RGB888
    EGL_DMA_BUF_PLANE0_FD_EXT, out_fd,
    EGL_DMA_BUF_PLANE0_PITCH_EXT, width * 3,
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
    EGL_NONE
  };
  // clang-format on
  auto out_img = create_image_khr(display_, context_, EGL_LINUX_DMA_BUF_EXT, NULL, out_attribs);
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[1]));
  GL(image_target_texture_2d_oes(GL_TEXTURE_EXTERNAL_OES, out_img));

  // bind output texture to framebuffer color attachment
  GL(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer));
  GL(glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_EXTERNAL_OES, textures[1], 0));

  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    std::cerr << "frame buffer is not complete" << std::endl;
    return false;
  }

  GL(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer));

  GL(glPixelStorei(GL_UNPACK_ALIGNMENT, 4));
  GL(glViewport(0, 0, width, height));

  GLfloat verts[] = { -1.0f, 3.0f, -1.0f, -1.0f, 3.0f, -1.0f };
  GLfloat frags[] = { 0.0f, 2.0f, 0.0f, 0.0f, 2.0f, 0.0f };

  GLProgram gl_program;
  if (!gl_program.set_shaders(vertex_shader, fragment_shader)) {
    return false;
  }
  GL(glUseProgram(gl_program.id()));

  GL(glActiveTexture(GL_TEXTURE0));
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[0]));

  GL(glEnableVertexAttribArray(0));
  GL(glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, verts));
  GL(glEnableVertexAttribArray(1));
  GL(glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, frags));

  GL(glDrawArrays(GL_TRIANGLES, 0, 3));

  GL(glFinish());

  GL(glDisableVertexAttribArray(0));
  GL(glDisableVertexAttribArray(1));
  GL(glBindFramebuffer(GL_FRAMEBUFFER, 0));
  GL(glDeleteFramebuffers(1, &framebuffer));
  GL(glDeleteTextures(2, textures));

  GL(destroy_image_khr(display_, src_img));
  GL(destroy_image_khr(display_, out_img));

  return true;
}

bool ConvertAccelerator::rgb8_to_nv12_opengles(int in_fd, int out_fd, int width, int height)
{
  if (!initialized_ && !egl_init()) {
    std::cerr << "EGL init failed" << std::endl;
    return false;
  }

  static const char * vertex_shader = R"(
    #version 320 es
    precision highp float;

    layout (location = 0) in vec2 v_position;
    layout (location = 1) in vec2 in_uv;

    out vec2 uv;

    void main()
    {
      gl_Position = vec4(v_position, 0.0, 1.0);
      uv = in_uv;
    }
    )";

  static const char * fragment_shader = R"(
    #version 320 es
    #extension GL_OES_EGL_image_external_essl3 : require
    #extension GL_EXT_YUV_target : require

    precision highp float;
    uniform samplerExternalOES ext_tex;

    in vec2 uv;
    layout(yuv) out vec4 color;

    void main()
    {
      vec4 source = texture(ext_tex, uv);
      color = vec4(rgb_2_yuv(source.rgb, itu_601), 1.0);
    }
    )";

  GLuint framebuffer;
  GLuint textures[2];
  GL(glGenFramebuffers(1, &framebuffer));
  GL(glGenTextures(2, textures));

  // set input texture
  // clang-format off
  EGLint in_attribs[32] = {
    EGL_WIDTH, width,
    EGL_HEIGHT, height,
    EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_BGR888,  // for external RGB888,
    EGL_DMA_BUF_PLANE0_FD_EXT, in_fd,
    EGL_DMA_BUF_PLANE0_PITCH_EXT, width * 3,
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
    EGL_NONE
  };
  // clang-format on
  auto src_img = create_image_khr(display_, context_, EGL_LINUX_DMA_BUF_EXT, NULL, in_attribs);
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[0]));
  GL(image_target_texture_2d_oes(GL_TEXTURE_EXTERNAL_OES, src_img));

  // set output texture
  // clang-format off
  EGLint out_attribs[32] = {
    EGL_WIDTH, width,
    EGL_HEIGHT, height,
    EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_NV12,
    EGL_DMA_BUF_PLANE0_FD_EXT, out_fd,
    EGL_DMA_BUF_PLANE0_PITCH_EXT, width,
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
    EGL_DMA_BUF_PLANE1_PITCH_EXT, width,
    EGL_DMA_BUF_PLANE1_OFFSET_EXT, width * height,
    EGL_NONE
  };
  // clang-format on
  auto out_img = create_image_khr(display_, context_, EGL_LINUX_DMA_BUF_EXT, NULL, out_attribs);
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[1]));
  GL(image_target_texture_2d_oes(GL_TEXTURE_EXTERNAL_OES, out_img));

  // bind output texture to framebuffer color attachment
  GL(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer));
  GL(glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_EXTERNAL_OES, textures[1], 0));

  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    std::cerr << "frame buffer is not complete" << std::endl;
    return false;
  }

  GL(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer));

  GL(glPixelStorei(GL_UNPACK_ALIGNMENT, 4));
  GL(glViewport(0, 0, width, height));

  GLfloat verts[] = { -1.0f, 3.0f, -1.0f, -1.0f, 3.0f, -1.0f };
  GLfloat frags[] = { 0.0f, 2.0f, 0.0f, 0.0f, 2.0f, 0.0f };

  GLProgram gl_program;
  if (!gl_program.set_shaders(vertex_shader, fragment_shader)) {
    return false;
  }
  GL(glUseProgram(gl_program.id()));

  GL(glActiveTexture(GL_TEXTURE0));
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, textures[0]));

  GL(glEnableVertexAttribArray(0));
  GL(glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, verts));
  GL(glEnableVertexAttribArray(1));
  GL(glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, frags));

  GL(glDrawArrays(GL_TRIANGLES, 0, 3));

  GL(glFinish());

  GL(glDisableVertexAttribArray(0));
  GL(glDisableVertexAttribArray(1));
  GL(glBindFramebuffer(GL_FRAMEBUFFER, 0));
  GL(glDeleteFramebuffers(1, &framebuffer));
  GL(glDeleteTextures(2, textures));

  GL(destroy_image_khr(display_, src_img));
  GL(destroy_image_khr(display_, out_img));

  return true;
}

bool ConvertAccelerator::egl_init()
{
  display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (display_ == EGL_NO_DISPLAY) {
    std::cerr << "Failed to get default display" << std::endl;
    return false;
  }

  EGLint major = 0, minor = 0;
  if (!eglInitialize(display_, &major, &minor)) {
    std::cerr << "egl init failed" << std::endl;
    return false;
  }

  // Set the rendering API in current thread.
  if (!eglBindAPI(EGL_OPENGL_ES_API)) {
    std::cerr << "Failed to set rendering API: " << std::hex << eglGetError() << std::endl;
    return false;
  }

  const EGLint attribs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };

  // Create EGL rendering context.
  auto context_ = eglCreateContext(display_, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, attribs);

  if (context_ == EGL_NO_CONTEXT) {
    std::cerr << "Failed to create EGL context: " << std::hex << eglGetError() << std::endl;
    return false;
  }

  /// connect the context to the surface
  if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
    std::cerr << "Failed to create EGL context: " << std::hex << eglGetError() << std::endl;
    eglDestroyContext(display_, context_);
    context_ = EGL_NO_CONTEXT;
    return false;
  }

  initialized_ = true;
  return true;
}

bool ConvertAccelerator::egl_deinit()
{
  if (display_ == EGL_NO_DISPLAY) {
    return true;
  }

  if (context_ != EGL_NO_CONTEXT) {
    if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT)) {
      std::cerr << "Fail release EGL context: " << std::hex << eglGetError() << std::endl;
      return false;
    }
    if (!eglDestroyContext(display_, context_)) {
      std::cerr << "Fail destroy EGL context: " << std::hex << eglGetError() << std::endl;
      return false;
    }
    context_ = EGL_NO_CONTEXT;
  }

  if (eglTerminate(display_) == EGL_FALSE) {
    std::cerr << "Fail to terminate EGL: " << std::hex << eglGetError() << std::endl;
    return false;
  }

  display_ = EGL_NO_DISPLAY;
  initialized_ = false;
  return true;
}

#endif

}  // namespace qrb::colorspace_convert_lib
