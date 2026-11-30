#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#define LOG_PATH "/tmp/dvkick.log"

static void lg(const char *fmt, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  FILE *f = fopen(LOG_PATH, "a");
  if (f)
  {
    fprintf(f, "[dvkick %ld] %s\n", (long)time(NULL), buf);
    fclose(f);
  }
}

typedef int (*commit_fn)(int fd, drmModeAtomicReqPtr req, uint32_t flags, void *user_data);
static commit_fn real_commit;

static atomic_int g_inflight_fd = -1;
static atomic_int g_inflight_since = 0;
static atomic_int g_kicked_once = 0;
static atomic_int g_kick_pending = 0;      /* kick requested by the flush heuristic */
static atomic_int g_last_kick = 0;         /* time of last kick */
static atomic_int g_signal_kick = 0;       /* kick requested via SIGUSR2 */

static uint32_t find_prop(int fd, uint32_t obj_id, uint32_t obj_type, const char *name)
{
  drmModeObjectProperties *props = drmModeObjectGetProperties(fd, obj_id, obj_type);
  if (!props)
    return 0;
  for (uint32_t i = 0; i < props->count_props; i++)
  {
    drmModePropertyRes *p = drmModeGetProperty(fd, props->props[i]);
    if (p && !strcmp(p->name, name))
    {
      uint32_t id = p->prop_id;
      drmModeFreeProperty(p);
      drmModeFreeObjectProperties(props);
      return id;
    }
    drmModeFreeProperty(p);
  }
  drmModeFreeObjectProperties(props);
  return 0;
}

static void kick(int fd)
{
  drmModeRes *res = drmModeGetResources(fd);
  if (!res)
    return;
  int conn_id = -1, crtc_id = -1;
  for (int i = 0; i < res->count_connectors && conn_id < 0; i++)
  {
    drmModeConnector *c = drmModeGetConnector(fd, res->connectors[i]);
    if (c)
    {
      if (c->connection == DRM_MODE_CONNECTED && c->encoder_id)
        conn_id = c->connector_id;
      drmModeFreeConnector(c);
    }
  }
  if (conn_id < 0)
  {
    drmModeFreeResources(res);
    return;
  }

  drmModeConnector *c = drmModeGetConnector(fd, conn_id);
  drmModeEncoder *enc = drmModeGetEncoder(fd, c->encoder_id);
  drmModeFreeConnector(c);
  crtc_id = enc->crtc_id;
  drmModeFreeEncoder(enc);

  drmModeCrtc *crtc = drmModeGetCrtc(fd, crtc_id);
  if (!crtc || !crtc->mode_valid)
  {
    if (crtc)
      drmModeFreeCrtc(crtc);
    drmModeFreeResources(res);
    return;
  }
  uint32_t mode_blob = 0;
  if (drmModeCreatePropertyBlob(fd, &crtc->mode, sizeof(crtc->mode), &mode_blob) != 0)
  {
    drmModeFreeCrtc(crtc);
    drmModeFreeResources(res);
    return;
  }
  drmModeFreeCrtc(crtc);

  uint32_t p_active = find_prop(fd, crtc_id, DRM_MODE_OBJECT_CRTC, "ACTIVE");
  uint32_t p_mode = find_prop(fd, crtc_id, DRM_MODE_OBJECT_CRTC, "MODE_ID");
  uint32_t p_crtc = find_prop(fd, conn_id, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID");

  lg("kick: disabling crtc %u", crtc_id);
  drmModeAtomicReq *req = drmModeAtomicAlloc();
  drmModeAtomicAddProperty(req, conn_id, p_crtc, 0);
  drmModeAtomicAddProperty(req, crtc_id, p_active, 0);
  drmModeAtomicAddProperty(req, crtc_id, p_mode, 0);
  int r = real_commit(fd, req, DRM_MODE_ATOMIC_ALLOW_MODESET, NULL);
  lg("kick: disable ret=%d errno=%s", r, strerror(errno));
  drmModeAtomicFree(req);

  usleep(150000);

  req = drmModeAtomicAlloc();
  drmModeAtomicAddProperty(req, conn_id, p_crtc, crtc_id);
  drmModeAtomicAddProperty(req, crtc_id, p_active, 1);
  drmModeAtomicAddProperty(req, crtc_id, p_mode, mode_blob);
  r = real_commit(fd, req, DRM_MODE_ATOMIC_ALLOW_MODESET, NULL);
  lg("kick: enable ret=%d errno=%s", r, strerror(errno));
  drmModeAtomicFree(req);
  drmModeDestroyPropertyBlob(fd, mode_blob);
  drmModeFreeResources(res);
}

static void on_sigusr2(int sig)
{
  (void)sig;
  atomic_store(&g_signal_kick, 1);
}

static int g_plane_ids[16];
static uint32_t g_plane_fb_props[16];
static int g_nplanes;

static void cache_plane_props(int fd)
{
  drmModeRes *res = drmModeGetResources(fd);
  if (!res)
    return;
  g_nplanes = 0;
  for (int i = 0; i < res->count_planes && g_nplanes < 16; i++)
  {
    uint32_t pid = res->planes[i];
    drmModePlaneRes *pr = drmModeGetPlaneResources(fd, pid);
    if (!pr)
      continue;
    uint32_t fbprop = 0;
    for (uint32_t k = 0; k < pr->count_props; k++)
    {
      drmModePropertyRes *p = drmModeGetProperty(fd, pr->props[k]);
      if (p)
      {
        if (!strcmp(p->name, "FB_ID"))
          fbprop = p->prop_id;
        drmModeFreeProperty(p);
      }
    }
    drmModeFreePlaneResources(pr);
    g_plane_ids[g_nplanes] = pid;
    g_plane_fb_props[g_nplanes] = fbprop;
    g_nplanes++;
  }
  drmModeFreeResources(res);
}

static void log_commit(int fd, drmModeAtomicReqPtr req, uint32_t flags, int ret)
{
  if (access("/tmp/dvkick.trace", F_OK) != 0)
    return;
  uint32_t cur = drmModeAtomicGetCursor(req);
  drmModeAtomicSetCursor(req, 0);
  int n = 0;
  for (;;)
  {
    uint32_t obj, prop;
    uint64_t val;
    if (drmModeAtomicGetPointer(req, &obj, &prop, &val) < 0)
      break;
    for (int i = 0; i < g_nplanes; i++)
    {
      if (obj == g_plane_ids[i] && prop == g_plane_fb_props[i] && g_plane_fb_props[i])
      {
        lg("plane %d FB -> %llu (flags %#x ret %d)", i, (unsigned long long)val, flags, ret);
        break;
      }
    }
    if (++n > 48)
      break;
  }
  drmModeAtomicSetCursor(req, cur);
}

static void *watchdog(void *unused)
{
  (void)unused;
  for (;;)
  {
    sleep(1);
    int now = (int)time(NULL);

    /* trigger 3: manual kick via SIGUSR2 (validation) */
    if (atomic_exchange(&g_signal_kick, 0))
    {
      int fd = atomic_load(&g_inflight_fd);
      int kickfd = fd >= 0 ? fd : open("/dev/dri/card1", O_RDWR | O_CLOEXEC);
      if (fd >= 0 || kickfd >= 0)
      {
        atomic_store(&g_last_kick, now);
        lg("signal kick");
        kick(kickfd);
        if (fd < 0 && kickfd >= 0)
          close(kickfd);
      }
      continue;
    }

    /* trigger 2: a kick scheduled shortly after an ALLOW_MODESET commit
     * (the DV tunnel re-Configure stages one at every flush) */
    if (atomic_load(&g_kick_pending))
    {
      if (now - atomic_load(&g_last_kick) >= 5)
      {
        int fd = atomic_load(&g_inflight_fd);
        int kickfd = fd >= 0 ? fd : open("/dev/dri/card1", O_RDWR | O_CLOEXEC);
        if (fd >= 0 || kickfd >= 0)
        {
          atomic_store(&g_last_kick, now);
          lg("flush-heuristic kick");
          kick(kickfd);
          if (fd < 0 && kickfd >= 0)
            close(kickfd);
        }
      }
      atomic_store(&g_kick_pending, 0);
      continue;
    }

    /* trigger 1: a blocking commit stuck for >= 3 s */
    int fd = atomic_load(&g_inflight_fd);
    if (fd < 0)
    {
      atomic_store(&g_kicked_once, 0);
      continue;
    }
    if (now - atomic_load(&g_inflight_since) < 3)
      continue;
    if (atomic_exchange(&g_kicked_once, 1))
      continue;
    lg("watchdog: blocking commit stuck, kicking");
    atomic_store(&g_last_kick, now);
    kick(fd);
  }
  return NULL;
}

int drmModeAtomicCommit(int fd, drmModeAtomicReqPtr req, uint32_t flags, void *user_data)
{
  if (!real_commit)
  {
    real_commit = (commit_fn)dlsym(RTLD_NEXT, "drmModeAtomicCommit");
    if (!real_commit)
      return -ENOSYS;
    struct sigaction sa = {.sa_handler = on_sigusr2};
    sigemptyset(&sa.sa_mask);
    sigaction(SIGUSR2, &sa, NULL);
    pthread_t t;
    pthread_create(&t, NULL, watchdog, NULL);
    pthread_detach(t);
    lg("shim loaded");
    cache_plane_props(open("/dev/dri/card1", O_RDWR | O_CLOEXEC));
    lg("planes: %d", g_nplanes);
  }

  int blocking = !(flags & DRM_MODE_ATOMIC_NONBLOCK);
  if (blocking)
  {
    atomic_store(&g_inflight_since, (int)time(NULL));
    atomic_store(&g_inflight_fd, fd);
  }
  int ret = real_commit(fd, req, flags, user_data);
  if (blocking)
    atomic_store(&g_inflight_fd, -1);

  log_commit(fd, req, flags, ret);

  /* A modeset outside the first seconds of playback is the DV tunnel's
   * flush staging: arm the kick. */
  if ((flags & DRM_MODE_ATOMIC_ALLOW_MODESET) && !(flags & DRM_MODE_ATOMIC_TEST_ONLY))
    atomic_store(&g_kick_pending, 1);

  return ret;
}
