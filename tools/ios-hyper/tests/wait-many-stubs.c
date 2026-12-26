#include "vk_sync.h"
#include "vk_device.h"
#include "vk_log.h"
VkResult vk_sync_init(struct vk_device*d,struct vk_sync*s,const struct vk_sync_type*t,enum vk_sync_flags f,uint64_t v){s->type=t;s->flags=f;return t->init(d,s,v);}
void vk_sync_finish(struct vk_device*d,struct vk_sync*s){s->type->finish(d,s);}
VkResult vk_sync_reset(struct vk_device*d,struct vk_sync*s){return s->type->reset(d,s);}
VkResult vk_sync_wait(struct vk_device*d,struct vk_sync*s,uint64_t v,enum vk_sync_wait_flags f,uint64_t t){return s->type->wait(d,s,v,f,t);}
VkResult _vk_device_set_lost(struct vk_device*d,const char*f,int l,const char*m,...){return VK_ERROR_DEVICE_LOST;}
VkResult __vk_errorf(const void*o,VkResult e,const char*f,int l,const char*m,...){return e;}
