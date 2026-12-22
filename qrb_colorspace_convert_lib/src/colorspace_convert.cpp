// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_colorspace_convert_lib/colorspace_convert.hpp"

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <mutex>

namespace qrb::colorspace_convert_lib
{

DmaFdPool::DmaFdPool(const std::string & heap_path, size_t max_free_per_size)
  : heap_path_(heap_path), max_free_per_size_(max_free_per_size)
{
}

DmaFdPool::~DmaFdPool()
{
  for (auto & entry : free_) {
    close(entry.second);
  }
}

int DmaFdPool::acquire(size_t size)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = free_.find(size);
    if (it != free_.end()) {
      int fd = it->second;
      free_.erase(it);
      return fd;
    }
  }

  int heap_fd = open(heap_path_.c_str(), O_RDWR | O_CLOEXEC);
  if (heap_fd < 0) {
    std::cerr << "DmaFdPool: open " << heap_path_ << " failed" << std::endl;
    return -1;
  }
  struct dma_heap_allocation_data alloc = {};
  alloc.len = size;
  alloc.fd_flags = O_RDWR | O_CLOEXEC;
  int ret = ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &alloc);
  close(heap_fd);
  if (ret != 0) {
    std::cerr << "DmaFdPool: dma heap alloc failed, size: " << size << std::endl;
    return -1;
  }
  return static_cast<int>(alloc.fd);
}

void DmaFdPool::give_back(int fd, size_t size)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (free_.count(size) >= max_free_per_size_) {
    close(fd);
    return;
  }
  free_.emplace(size, fd);
}

#ifndef USE_OPENCV_BACKEND
namespace
{
// Process-wide lock around the GL work that is not thread safe in the Adreno driver.
// Root cause (Adreno user-mode driver, qcom-adreno1 1.855.3 / libgbm-msm 1.2.3): destroying an
// EGLImage unmaps the driver's CPU view of the buffer twice. The driver first munmap()s a mapping
// that actually belongs to GBM, then does a kgsl ioctl, then GBM munmap()s the same address again.
// Any mmap() made by another thread of the process in between (another import, malloc of a large
// block, a camera/ROS buffer) gets that address and is torn down by the second munmap(): SEGV later
// in glDrawArrays or in unrelated code. Separate processes are not affected.
// This lock keeps the driver's own mappings (created lazily at the first draw of a new image) and
// its destroys away from each other. It cannot protect mmap() calls made elsewhere in the process,
// so the real mitigation is to not destroy EGLImages while streaming: see acquire_image(). The fix
// belongs in the driver.
// Conversions whose input and output images are both already cached import nothing and destroy
// nothing, and drawing with cached images from several threads at once is safe on this driver, so
// by default they run without the lock (see GlLockMode). Pooled buffers hit the cache on every
// frame after the first, which is what lets several converters of one process use the GPU in
// parallel.
std::mutex & gl_mutex()
{
  static std::mutex m;
  return m;
}

// How much of a conversion holds gl_mutex(). Env QRB_CSC_GL_LOCK:
//   miss   (default) only conversions that import or destroy an EGLImage (cache miss, eviction,
//          first call of a converter) take the lock, and release it while waiting for the GPU;
//   submit every conversion takes the lock, released while waiting for the GPU;
//   full   every conversion holds the lock from start to end (fully serialized).
// QRB_CSC_SERIALIZE_GL=1 is accepted as an alias of "full".
enum class GlLockMode
{
  kMiss,
  kSubmit,
  kFull
};

GlLockMode gl_lock_mode()
{
  static const GlLockMode mode = [] {
    const char * s = std::getenv("QRB_CSC_SERIALIZE_GL");
    if (s != nullptr && std::strcmp(s, "0") != 0) {
      return GlLockMode::kFull;
    }
    const char * e = std::getenv("QRB_CSC_GL_LOCK");
    if (e != nullptr && std::strcmp(e, "full") == 0) {
      return GlLockMode::kFull;
    }
    if (e != nullptr && std::strcmp(e, "submit") == 0) {
      return GlLockMode::kSubmit;
    }
    return GlLockMode::kMiss;
  }();
  return mode;
}
}  // namespace
#endif

ConvertAccelerator::~ConvertAccelerator()
{
#ifndef USE_OPENCV_BACKEND
  std::lock_guard<std::mutex> instance_lock(instance_mutex_);
  std::lock_guard<std::mutex> lock(gl_mutex());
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

namespace
{
// Extension entry points are resolved at runtime: the glvnd libEGL/libGLESv2 dispatch libraries do
// not export them, so linking against the prototypes leaves undefined symbols in this library.
PFNEGLCREATEIMAGEKHRPROC p_egl_create_image = nullptr;
PFNEGLDESTROYIMAGEKHRPROC p_egl_destroy_image = nullptr;
PFNGLEGLIMAGETARGETTEXTURE2DOESPROC p_gl_image_target_texture = nullptr;
PFNEGLCREATESYNCKHRPROC p_egl_create_sync = nullptr;
PFNEGLCLIENTWAITSYNCKHRPROC p_egl_client_wait_sync = nullptr;
PFNEGLDESTROYSYNCKHRPROC p_egl_destroy_sync = nullptr;

// Process-wide EGL display. EGL_DEFAULT_DISPLAY is shared by every user in the process, so it is
// initialized exactly once and never terminated: eglTerminate would invalidate the display for
// every other ConvertAccelerator (EGL_NOT_INITIALIZED), and each initialize/terminate cycle leaks
// ~52 KB inside the Adreno driver. The display lives until the process exits.
// EGL_DEFAULT_DISPLAY needs a running compositor (e.g. weston); using GBM instead would remove
// that dependency but is not implemented.
EGLDisplay shared_display()
{
  static std::mutex mutex;
  static EGLDisplay display = EGL_NO_DISPLAY;
  std::lock_guard<std::mutex> lock(mutex);
  if (display != EGL_NO_DISPLAY) {
    return display;
  }

  EGLDisplay d = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  if (d == EGL_NO_DISPLAY) {
    std::cerr << "Failed to get default display" << std::endl;
    return EGL_NO_DISPLAY;
  }
  EGLint major = 0, minor = 0;
  if (!eglInitialize(d, &major, &minor)) {
    std::cerr << "egl init failed" << std::endl;
    return EGL_NO_DISPLAY;
  }

  // The extension entry points are resolved here rather than linked, because the glvnd libEGL and
  // libGLESv2 dispatch libraries do not export them. Any missing entry point fails initialization
  // (and the next call retries).
  p_egl_create_image =
      reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
  p_egl_destroy_image =
      reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
  p_gl_image_target_texture =
      reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(eglGetProcAddress("glEGLImageTargetText"
                                                                              "ure2DOES"));
  p_egl_create_sync =
      reinterpret_cast<PFNEGLCREATESYNCKHRPROC>(eglGetProcAddress("eglCreateSyncKHR"));
  p_egl_client_wait_sync =
      reinterpret_cast<PFNEGLCLIENTWAITSYNCKHRPROC>(eglGetProcAddress("eglClientWaitSyncKHR"));
  p_egl_destroy_sync =
      reinterpret_cast<PFNEGLDESTROYSYNCKHRPROC>(eglGetProcAddress("eglDestroySyncKHR"));
  if (!p_egl_create_image || !p_egl_destroy_image || !p_gl_image_target_texture ||
      !p_egl_create_sync || !p_egl_client_wait_sync || !p_egl_destroy_sync) {
    std::cerr << "Required EGL/GLES extension functions are not available" << std::endl;
    return EGL_NO_DISPLAY;
  }
  display = d;
  return display;
}

// Releases the calling thread's EGL context when a conversion ends, on every return path.
// A context can be current on only one thread at a time; releasing it after each call lets a
// different thread (e.g. another worker of a multi-threaded executor) use the converter next.
struct ContextReleaser
{
  EGLDisplay display;
  ~ContextReleaser() { eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT); }
};

// Full-screen triangle; client-side arrays must stay valid until the draw call reads them.
const GLfloat kVerts[] = { -1.0f, 3.0f, -1.0f, -1.0f, 3.0f, -1.0f };
const GLfloat kUVs[] = { 0.0f, 2.0f, 0.0f, 0.0f, 2.0f, 0.0f };

const char * kVertexShader = R"(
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

const char * kNv12ToRgb8FragmentShader = R"(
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

const char * kRgb8ToNv12FragmentShader = R"(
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

// Minimum dmabuf size the GPU path needs for a w x h image. The sampler can read past the end
// of the last row, so RGB needs one extra page; a buffer without it works but takes a GPU page
// fault (~15 ms stall) that is not reported as an error. Checking here turns that silent
// slowdown into an explicit failure.
constexpr size_t kGpuTailSlack = 4096;
size_t required_size(uint32_t fourcc, int width, int height)
{
  size_t pixels = static_cast<size_t>(width) * static_cast<size_t>(height);
  return fourcc == DRM_FORMAT_NV12 ? pixels * 3 / 2 : pixels * 3 + kGpuTailSlack;
}

bool check_dmabuf_size(int fd, uint32_t fourcc, int width, int height, const char * what)
{
  // The fd's file offset is shared with every dup() of it, so restore the caller's offset instead of
  // assuming it was 0.
  off_t saved = lseek(fd, 0, SEEK_CUR);
  if (saved < 0) {
    return true;  // not seekable: cannot verify, let the import report real errors
  }
  off_t actual = lseek(fd, 0, SEEK_END);
  lseek(fd, saved, SEEK_SET);
  if (actual < 0) {
    return true;
  }
  size_t need = required_size(fourcc, width, height);
  if (static_cast<size_t>(actual) < need) {
    std::cerr << what << " dmabuf too small: " << actual << " bytes, need at least " << need
              << " for " << width << "x" << height
              << " (width/height must be the aligned size; RGB needs +4096 tail slack)"
              << std::endl;
    return false;
  }
  return true;
}
}  // namespace

bool ConvertAccelerator::nv12_to_rgb8_opengles(int in_fd, int out_fd, int width, int height)
{
  // DRM_FORMAT_BGR888 is byte order R,G,B in memory, i.e. "rgb8"
  return convert_opengles(in_fd, DRM_FORMAT_NV12, out_fd, DRM_FORMAT_BGR888, width, height,
      nv12_to_rgb8_program_, kNv12ToRgb8FragmentShader);
}

bool ConvertAccelerator::rgb8_to_nv12_opengles(int in_fd, int out_fd, int width, int height)
{
  return convert_opengles(in_fd, DRM_FORMAT_BGR888, out_fd, DRM_FORMAT_NV12, width, height,
      rgb8_to_nv12_program_, kRgb8ToNv12FragmentShader);
}

// Shared GL path for both conversion directions. Steps:
//   1. lazily initialize EGL and build the program (once per direction, see comment below);
//   2. map both dmabufs to EGLImages via acquire_image() (looked up in or added to the cache);
//   3. attach the output texture to the FBO, draw one full-screen triangle that samples the input;
//   4. wait for the GPU with wait_gpu() so the output is complete when we return;
//   5. detach the output texture from the FBO.
bool ConvertAccelerator::convert_opengles(int in_fd,
    uint32_t in_fourcc,
    int out_fd,
    uint32_t out_fourcc,
    int width,
    int height,
    std::unique_ptr<GLProgram> & program,
    const char * fragment_shader)
{
  if (width <= 0 || height <= 0 || !check_dmabuf_size(in_fd, in_fourcc, width, height, "input") ||
      !check_dmabuf_size(out_fd, out_fourcc, width, height, "output")) {
    return false;
  }
  // instance_mutex_: one conversion at a time on this converter (its context, FBO and caches are
  // not thread safe). gl_mutex(): process-wide, see the comment there. In the default mode it is
  // skipped when this call will neither import nor destroy anything: converter initialized, program
  // and FBO built, both images cached. Holding instance_mutex_ keeps the cache unchanged until the
  // images are looked up again below.
  std::lock_guard<std::mutex> instance_lock(instance_mutex_);
  const bool all_cached = gl_lock_mode() == GlLockMode::kMiss && initialized_ && program &&
                          framebuffer_ != GL_NONE && is_cached(in_fd, in_fourcc, width, height) &&
                          is_cached(out_fd, out_fourcc, width, height);
  std::unique_lock<std::mutex> lock(gl_mutex(), std::defer_lock);
  if (!all_cached) {
    lock.lock();
  }
  if (!initialized_ && !egl_init()) {
    std::cerr << "EGL init failed" << std::endl;
    return false;
  }
  if (!make_current()) {
    return false;
  }
  ContextReleaser releaser{ display_ };

  // Shaders are compiled and linked once per conversion type, not per frame. The program lives in
  // a member (nv12_to_rgb8_program_ / rgb8_to_nv12_program_), so it survives across calls.
  // If set_shaders() fails the program is reset and the next call retries the build.
  if (!program) {
    program = std::make_unique<GLProgram>();
    if (!program->set_shaders(kVertexShader, fragment_shader)) {
      program.reset();
      return false;
    }
  }
  // One FBO is reused for every call; only its color attachment changes per conversion.
  if (framebuffer_ == GL_NONE) {
    GL(glGenFramebuffers(1, &framebuffer_));
  }

  ImportedImage in_img, out_img;
  if (!acquire_image(in_fd, in_fourcc, width, height, in_img)) {
    std::cerr << "import input dmabuf failed" << std::endl;
    return false;
  }
  if (!acquire_image(out_fd, out_fourcc, width, height, out_img)) {
    std::cerr << "import output dmabuf failed" << std::endl;
    return false;
  }

  bool ok = true;
  GL(glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_));
  GL(glFramebufferTexture2D(
      GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_EXTERNAL_OES, out_img.texture, 0));

  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    std::cerr << "frame buffer is not complete" << std::endl;
    ok = false;
  } else {
    GL(glViewport(0, 0, width, height));
    GL(glUseProgram(program->id()));
    GL(glActiveTexture(GL_TEXTURE0));
    GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, in_img.texture));

    GL(glEnableVertexAttribArray(0));
    GL(glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, kVerts));
    GL(glEnableVertexAttribArray(1));
    GL(glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 0, kUVs));

    // One full-screen triangle covers the whole output; each output pixel runs the fragment shader
    // once and samples the input texture (the sampler does the YUV->RGB conversion for NV12 input).
    GL(glDrawArrays(GL_TRIANGLES, 0, 3));
    ok = wait_gpu(lock);

    GL(glDisableVertexAttribArray(0));
    GL(glDisableVertexAttribArray(1));
  }

  // detach so a cached texture is never left attached when it is later deleted
  GL(glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_EXTERNAL_OES, 0, 0));
  GL(glBindFramebuffer(GL_FRAMEBUFFER, 0));
  return ok;
}

// Waits until the GPU has finished the draw submitted by convert_opengles().
// Uses an EGL fence polled with timeout 0 (spin) instead of glFinish(). A blocking wait sleeps in
// the kernel and pays a wake-up latency of ~1-2 ms per frame, which is larger than the GPU work
// itself for these sizes. Spinning is bounded by kSpinBudgetMs; past that we fall back to a
// blocking wait so an unexpectedly slow GPU does not keep a CPU core busy indefinitely. If fence
// creation fails, fall back to glFinish(). If `gl_lock` (the process-wide gl_mutex()) is held, it
// is released during the wait unless the lock mode is "full", and is held again when this returns;
// if it is not held, it is not taken. The context stays current on this thread meanwhile; no other
// thread uses it because the caller holds instance_mutex_.
bool ConvertAccelerator::wait_gpu(std::unique_lock<std::mutex> & gl_lock)
{
  EGLSyncKHR sync = p_egl_create_sync(display_, EGL_SYNC_FENCE_KHR, nullptr);
  if (sync == EGL_NO_SYNC_KHR) {
    GL(glFinish());
    return true;
  }
  GL(glFlush());
  // The submitted work is in the driver's queue; other converters may now import and submit.
  const bool relock = gl_lock.owns_lock() && gl_lock_mode() != GlLockMode::kFull;
  if (relock) {
    gl_lock.unlock();
  }

  // A blocking wait sleeps in the kernel and adds ~1-2 ms of wake-up latency per frame on this
  // GPU, several times the GPU work itself. Poll the fence instead, bounded by a time budget.
  const auto start = std::chrono::steady_clock::now();
  EGLint status;
  while ((status = p_egl_client_wait_sync(display_, sync, 0, 0)) == EGL_TIMEOUT_EXPIRED_KHR) {
    const std::chrono::duration<double, std::milli> spent =
        std::chrono::steady_clock::now() - start;
    if (spent.count() > kSpinBudgetMs) {
      status = p_egl_client_wait_sync(display_, sync, 0, EGL_FOREVER_KHR);
      break;
    }
  }
  if (relock) {
    gl_lock.lock();
  }
  p_egl_destroy_sync(display_, sync);

  if (status != EGL_CONDITION_SATISFIED_KHR) {
    std::cerr << "wait for GPU fence failed: " << std::hex << eglGetError() << std::dec
              << std::endl;
    return false;
  }
  return true;
}

// Returns an EGLImage-backed texture for a dmabuf.
// The key is (st_dev, st_ino, fourcc, width, height). The inode identifies the buffer for its whole
// lifetime, whereas fd numbers are reused by the kernel, so an fd-based key could hit a stale
// image.
// - Cache hit: the entry is moved to the front (most recently used) and returned.
// - Miss: imported and inserted at the front of the LRU cache (capacity kImageCacheCapacity); the
//   least recently used entry is released when the cache is full.
// Every buffer is cached from its first sighting, so a pooled buffer is imported once and never
// destroyed while streaming: destroying an EGLImage is what triggers the driver's double munmap
// (see gl_mutex()). The price: one-shot buffers stay pinned (the EGLImage holds a reference to the
// dmabuf) until they are evicted, at most kImageCacheCapacity buffers per converter.
// Requires the producer to have finished writing the buffer before this call.
bool ConvertAccelerator::acquire_image(int fd,
    uint32_t fourcc,
    int width,
    int height,
    ImportedImage & out)
{
  // fstat gives the device and inode numbers that identify the buffer (see the key note above).
  struct stat st;
  if (fstat(fd, &st) != 0) {
    std::cerr << "fstat dmabuf failed, fd: " << fd << std::endl;
    return false;
  }

  // Look for an existing import of this buffer in the same format and size (is_cached() matches
  // the same way).
  for (auto it = image_cache_.begin(); it != image_cache_.end(); ++it) {
    if (it->dev == st.st_dev && it->ino == st.st_ino && it->fourcc == fourcc &&
        it->width == width && it->height == height) {
      image_cache_.splice(image_cache_.begin(), image_cache_, it);
      out = image_cache_.front();
      return true;
    }
  }

  ImportedImage img;
  img.dev = st.st_dev;
  img.ino = st.st_ino;
  img.fourcc = fourcc;
  img.width = width;
  img.height = height;

  // clang-format off
  EGLint attribs[32];
  int n = 0;
  attribs[n++] = EGL_WIDTH;                      attribs[n++] = width;
  attribs[n++] = EGL_HEIGHT;                     attribs[n++] = height;
  attribs[n++] = EGL_LINUX_DRM_FOURCC_EXT;       attribs[n++] = static_cast<EGLint>(fourcc);
  attribs[n++] = EGL_DMA_BUF_PLANE0_FD_EXT;      attribs[n++] = fd;
  attribs[n++] = EGL_DMA_BUF_PLANE0_OFFSET_EXT;  attribs[n++] = 0;
  if (fourcc == DRM_FORMAT_NV12) {
    attribs[n++] = EGL_DMA_BUF_PLANE0_PITCH_EXT; attribs[n++] = width;
    attribs[n++] = EGL_DMA_BUF_PLANE1_FD_EXT;    attribs[n++] = fd;
    attribs[n++] = EGL_DMA_BUF_PLANE1_OFFSET_EXT; attribs[n++] = width * height;
    attribs[n++] = EGL_DMA_BUF_PLANE1_PITCH_EXT; attribs[n++] = width;
  } else {
    attribs[n++] = EGL_DMA_BUF_PLANE0_PITCH_EXT; attribs[n++] = width * 3;
  }
  attribs[n++] = EGL_NONE;
  // clang-format on

  // EGL_LINUX_DMA_BUF_EXT requires EGL_NO_CONTEXT. NV12 is described as two planes that come from
  // the same dmabuf: Y at offset 0, UV at offset width*height, both with pitch = width.
  // RGB is a single plane with pitch = width*3.
  img.image = p_egl_create_image(display_, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attribs);
  if (img.image == EGL_NO_IMAGE_KHR) {
    std::cerr << "eglCreateImageKHR failed: " << std::hex << eglGetError() << std::dec << std::endl;
    return false;
  }
  GL(glGenTextures(1, &img.texture));
  GL(glBindTexture(GL_TEXTURE_EXTERNAL_OES, img.texture));
  GL(p_gl_image_target_texture(GL_TEXTURE_EXTERNAL_OES, img.image));

  image_cache_.push_front(img);
  if (image_cache_.size() > kImageCacheCapacity) {
    release_image(image_cache_.back());
    image_cache_.pop_back();
  }
  out = img;
  return true;
}

bool ConvertAccelerator::is_cached(int fd, uint32_t fourcc, int width, int height) const
{
  struct stat st;
  if (fstat(fd, &st) != 0) {
    return false;  // acquire_image() reports the error
  }
  for (const auto & img : image_cache_) {
    if (img.dev == st.st_dev && img.ino == st.st_ino && img.fourcc == fourcc &&
        img.width == width && img.height == height) {
      return true;
    }
  }
  return false;
}

void ConvertAccelerator::release_image(ImportedImage & img)
{
  if (img.texture != GL_NONE) {
    GL(glDeleteTextures(1, &img.texture));
    img.texture = GL_NONE;
  }
  // Destroy on the GL thread, under gl_mutex(). Every destroy is a hazard on the Adreno driver
  // (double munmap, see gl_mutex()), which is why acquire_image() keeps images cached instead of
  // destroying them per frame, and why destroying from a helper thread is not an option.
  if (img.image != EGL_NO_IMAGE_KHR) {
    p_egl_destroy_image(display_, img.image);
    img.image = EGL_NO_IMAGE_KHR;
  }
}

// Binds the converter's context to the calling thread. The context is released at the end of every
// conversion (ContextReleaser), so any thread can take it; callers are serialized by
// instance_mutex_. eglBindAPI is per-thread state, so it is set here and not only at init.
bool ConvertAccelerator::make_current()
{
  // Skip the call when the context is already current on this thread.
  if (eglGetCurrentContext() == context_) {
    return true;
  }
  if (!eglBindAPI(EGL_OPENGL_ES_API)) {
    std::cerr << "Failed to set rendering API: " << std::hex << eglGetError() << std::dec
              << std::endl;
    return false;
  }
  if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
    std::cerr << "Failed to make EGL context current: " << std::hex << eglGetError() << std::dec
              << std::endl;
    return false;
  }
  return true;
}

// Creates this converter's own context on the shared process-wide display (see shared_display()).
// The context is not made current here; convert_opengles() does that and releases it afterwards.
bool ConvertAccelerator::egl_init()
{
  display_ = shared_display();
  if (display_ == EGL_NO_DISPLAY) {
    return false;
  }
  if (!eglBindAPI(EGL_OPENGL_ES_API)) {
    std::cerr << "Failed to set rendering API: " << std::hex << eglGetError() << std::dec
              << std::endl;
    return false;
  }

  const EGLint attribs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
  context_ = eglCreateContext(display_, EGL_NO_CONFIG_KHR, EGL_NO_CONTEXT, attribs);
  if (context_ == EGL_NO_CONTEXT) {
    std::cerr << "Failed to create EGL context: " << std::hex << eglGetError() << std::dec
              << std::endl;
    return false;
  }

  initialized_ = true;
  return true;
}

// Releases the cached images, FBO and programs while the context is current, then destroys this
// converter's context. The shared display is left initialized for other converters (see
// shared_display()). Must not be called while another thread is inside a conversion on this object.
bool ConvertAccelerator::egl_deinit()
{
  if (display_ == EGL_NO_DISPLAY) {
    return true;
  }

  if (context_ != EGL_NO_CONTEXT) {
    // GL objects must be released while the context is current
    if (make_current()) {
      for (auto & img : image_cache_) {
        release_image(img);
      }
      if (framebuffer_ != GL_NONE) {
        GL(glDeleteFramebuffers(1, &framebuffer_));
      }
      nv12_to_rgb8_program_.reset();
      rgb8_to_nv12_program_.reset();
    } else {
      // No context, so the textures cannot be deleted, but eglDestroyImageKHR needs only the
      // display. Destroy the images here so they are not leaked when the cache is cleared.
      for (auto & img : image_cache_) {
        if (img.image != EGL_NO_IMAGE_KHR) {
          p_egl_destroy_image(display_, img.image);
          img.image = EGL_NO_IMAGE_KHR;
        }
      }
    }
    image_cache_.clear();
    framebuffer_ = GL_NONE;

    if (!eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT)) {
      std::cerr << "Fail release EGL context: " << std::hex << eglGetError() << std::dec
                << std::endl;
      return false;
    }
    if (!eglDestroyContext(display_, context_)) {
      std::cerr << "Fail destroy EGL context: " << std::hex << eglGetError() << std::dec
                << std::endl;
      return false;
    }
    context_ = EGL_NO_CONTEXT;
  }

  display_ = EGL_NO_DISPLAY;
  initialized_ = false;
  return true;
}

#endif

}  // namespace qrb::colorspace_convert_lib
