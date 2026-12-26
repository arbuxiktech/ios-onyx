/* Minimal AArch64 UEFI chainloader: starts "loader.efi" from the XNUP payload at PAYLOAD_BASE. */
#include "../../arch/arm64/boot/efi.h"

#ifndef PAYLOAD_BASE
#define PAYLOAD_BASE     0xA8000000ULL
#endif
#define PAYLOAD_MAX_SIZE 0x04000000ULL
#define PAYLOAD_MAGIC    0x50554E58U /* "XNUP" */

struct xnup_header {
	uint32_t magic;
	uint32_t size;
};

struct xnup_entry {
	char name[16];
	uint32_t size;
	uint32_t reserved;
};

typedef efi_status (EFIAPI *load_image_fn)(
	uint8_t boot_policy,
	efi_handle parent_image,
	void *device_path,
	void *source_buffer,
	uint64_t source_size,
	efi_handle *image_handle);

typedef efi_status (EFIAPI *start_image_fn)(
	efi_handle image_handle,
	uint64_t *exit_data_size,
	char16 **exit_data);

static int
is_loader_name(const char name[16])
{
	static const char target[] = "loader.efi";
	for (unsigned i = 0; i < sizeof(target); i++) {
		if (name[i] != target[i]) {
			return 0;
		}
	}
	return 1;
}

static void
say(efi_system_table *st, const char16 *s)
{
	if (st && st->con_out && st->con_out->output_string) {
		st->con_out->output_string(st->con_out, s);
	}
}

efi_status EFIAPI
efi_main(efi_handle image, efi_system_table *st)
{
	const struct xnup_header *hdr = (const struct xnup_header *)(uintptr_t)PAYLOAD_BASE;
	if (hdr->magic != PAYLOAD_MAGIC || hdr->size == 0 || hdr->size > PAYLOAD_MAX_SIZE) {
		say(st, u"ios-hyper chainload: no XNUP payload at PAYLOAD_BASE\r\n");
		return 1;
	}

	const uint8_t *cur = (const uint8_t *)(hdr + 1);
	const uint8_t *end = cur + hdr->size;

	while (cur + sizeof(struct xnup_entry) <= end) {
		const struct xnup_entry *e = (const struct xnup_entry *)cur;
		if (e->name[0] == 0) {
			break;
		}
		const uint8_t *data = cur + sizeof(*e);
		if ((uint64_t)(end - data) < e->size) {
			break;
		}
		if (is_loader_name(e->name)) {
			load_image_fn load_image = (load_image_fn)st->bs->load_image;
			start_image_fn start_image = (start_image_fn)st->bs->start_image;
			efi_handle child = NULL;
			efi_status rc = load_image(0, image, NULL, (void *)(uintptr_t)data, e->size, &child);
			if (rc != 0) {
				say(st, u"ios-hyper chainload: LoadImage(loader.efi) failed\r\n");
				return rc;
			}
			rc = start_image(child, NULL, NULL);
			if (rc != 0) {
				say(st, u"ios-hyper chainload: StartImage(loader.efi) failed\r\n");
			}
			return rc;
		}
		uint64_t step = (uint64_t)sizeof(*e) + (((uint64_t)e->size + 15ULL) & ~15ULL);
		if (step > (uint64_t)(end - cur)) {
			break;
		}
		cur += step;
	}

	say(st, u"ios-hyper chainload: loader.efi not found in XNUP payload\r\n");
	return 1;
}
