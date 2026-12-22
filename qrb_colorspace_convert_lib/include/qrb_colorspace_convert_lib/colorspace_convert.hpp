// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_COLORSPACE_CONVERT_LIB__COLORSPACE_CONVERT_HPP_
#define QRB_COLORSPACE_CONVERT_LIB__COLORSPACE_CONVERT_HPP_

#ifdef USE_OPENCV_BACKEND
#include <memory>
#include <opencv4/opencv2/opencv.hpp>
#else
#include <drm/drm_fourcc.h>
#include <sys/types.h>

#include <cstdint>
#include <list>
#include <memory>

#include "qrb_colorspace_convert_lib/opengles_common.hpp"
#endif

#include <cstddef>
#include <map>
#include <mutex>
#include <string>

namespace qrb::colorspace_convert_lib
{

/// Recycles dmabuf file descriptors for output images.
///
/// Why it exists: the GL backend caches the EGLImage imported from each dmabuf (keyed by the
/// buffer's inode). If the caller allocates a brand-new output buffer for every frame the cache
/// never hits and every frame pays the import/destroy cost. Handing out the same few buffers
/// again makes the cache hit. Use it for the output of ConvertAccelerator.
///
/// Contract:
///  - acquire() returns an fd owned by the pool; the caller must NOT close it, and must hand it
///    back with give_back() once nobody reads the image any more.
///  - give_back() keeps at most `max_free_per_size` idle buffers per size, the rest are closed.
///  - The destructor closes idle buffers only. Buffers still in use keep their fd; the caller
///    is responsible for closing those if give_back() is no longer going to be called.
/// Thread safe.
class DmaFdPool
{
public:
  explicit DmaFdPool(const std::string & heap_path = "/dev/dma_heap/system",
      size_t max_free_per_size = 4);
  ~DmaFdPool();
  DmaFdPool(const DmaFdPool &) = delete;
  DmaFdPool & operator=(const DmaFdPool &) = delete;

  /// @return a dmabuf fd of at least `size` bytes (exactly `size`), or -1 on failure
  int acquire(size_t size);
  /// Return an fd obtained from acquire(); `size` must be the size passed to acquire().
  void give_back(int fd, size_t size);

private:
  std::string heap_path_;
  size_t max_free_per_size_;
  std::mutex mutex_;
  std::multimap<size_t, int> free_;  // size -> fd
};

class ConvertAccelerator
{
public:
  ~ConvertAccelerator();

  // Always declare both sets of methods, but only implement the active backend
#ifdef USE_OPENCV_BACKEND
  /// Convert NV12 to RGB8 using OpenCV
  /// @param in_fd input DMA_BUF file descriptor
  /// @param out_fd output DMA_BUF file descriptor
  /// @param width image width
  /// @param height image height
  bool nv12_to_rgb8_opencv(int in_fd, int out_fd, int width, int height);

  /// Convert RGB8 to NV12 using OpenCV
  /// @param in_fd input DMA_BUF file descriptor
  /// @param out_fd output DMA_BUF file descriptor
  /// @param width image width
  /// @param height image height
  bool rgb8_to_nv12_opencv(int in_fd, int out_fd, int width, int height);
#else
  /// Convert NV12 to RGB8 using OpenGL ES
  /// @param in_fd input DMA_BUF file descriptor
  /// @param out_fd output DMA_BUF file descriptor
  /// @param width image width, need align with GPU supported size
  /// @param height image height, need align with GPU supported size
  bool nv12_to_rgb8_opengles(int in_fd, int out_fd, int width, int height);

  /// Convert RGB8 to NV12 using OpenGL ES
  /// @param in_fd input DMA_BUF file descriptor
  /// @param out_fd output DMA_BUF file descriptor
  /// @param width image width, need align with GPU supported size
  /// @param height image height, need align with GPU supported size
  bool rgb8_to_nv12_opengles(int in_fd, int out_fd, int width, int height);
#endif

private:
#ifndef USE_OPENCV_BACKEND
  /// A dmabuf imported as an EGLImage and bound to an external texture.
  /// Keyed by the dmabuf inode, which is unique for the buffer's lifetime (fd numbers are reused).
  struct ImportedImage
  {
    dev_t dev = 0;
    ino_t ino = 0;
    uint32_t fourcc = 0;
    int width = 0;
    int height = 0;
    EGLImageKHR image = EGL_NO_IMAGE_KHR;
    GLuint texture = GL_NONE;
  };

  /// Look up or import a dmabuf. Every import goes into an LRU cache (capacity
  /// kImageCacheCapacity) and stays there until it is evicted or the converter is destroyed, so a
  /// pooled buffer is imported once and its EGLImage is never destroyed while streaming.
  bool acquire_image(int fd, uint32_t fourcc, int width, int height, ImportedImage & out);
  /// True if the dmabuf is already in the cache with this format and size (no GL call).
  bool is_cached(int fd, uint32_t fourcc, int width, int height) const;
  void release_image(ImportedImage & img);
  bool convert_opengles(int in_fd,
      uint32_t in_fourcc,
      int out_fd,
      uint32_t out_fourcc,
      int width,
      int height,
      std::unique_ptr<GLProgram> & program,
      const char * fragment_shader);
  /// Wait for submitted GPU work: spin on a fence (low latency), fall back to a blocking wait.
  /// If `gl_lock` is held it is released during the wait (except in "full" lock mode) and held
  /// again on return.
  bool wait_gpu(std::unique_lock<std::mutex> & gl_lock);

  bool egl_init();
  bool egl_deinit();
  bool make_current();

  EGLDisplay display_ = EGL_NO_DISPLAY;  // process-wide shared display, not owned
  EGLContext context_ = EGL_NO_CONTEXT;
  bool initialized_ = false;
  std::mutex instance_mutex_;  // one conversion at a time on this converter

  GLuint framebuffer_ = GL_NONE;
  std::unique_ptr<GLProgram> nv12_to_rgb8_program_;
  std::unique_ptr<GLProgram> rgb8_to_nv12_program_;

  std::list<ImportedImage> image_cache_;  // most recently used first
  static constexpr size_t kImageCacheCapacity = 16;
  static constexpr double kSpinBudgetMs = 20.0;
#endif
};

}  // namespace qrb::colorspace_convert_lib

#endif  // QRB_COLORSPACE_CONVERT_LIB__COLORSPACE_CONVERT_HPP_
