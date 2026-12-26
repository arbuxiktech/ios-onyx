/* Part of the loader (included by loader.c, not compiled alone): the one partition a write may reach: is this it?. */
/*
 * Is this partition the one a write may reach? Everything about it has to be what it was when the
 * port was set up; one field out of place and nothing is written this run. The name UEFI reports
 * is already in bp->name (ufs_name), in ASCII.
 */
static uint8_t own_probe_blk[4096] __attribute__((aligned(4096)));

static int
block_is_darwin(const efi_partition_info *info, const efi_block_io *bio, const struct loader_block_part *bp)
{
	static const char name_darwin[] = "darwin";
	static const char name_ios[] = "ios";
	const char *why = NULL;
	int is_ios = memcmp(bp->name, name_ios, sizeof(name_ios)) == 0;
	int is_darwin = memcmp(bp->name, name_darwin, sizeof(name_darwin)) == 0;

	if (!is_darwin && !is_ios) {
		return 0;               /* another partition: nothing to say about it */
	}
	/*
	 * (onyx) Dynamic verification of the "ios" GPT partition when board.dts has no fixed storage { } bounds:
	 * require exact GPT name "ios", 4 KB blocks, >= 16 GiB, writable, and a valid Apple APFS container ("NXSB")
	 * at block 0; place write_first at max(8 GiB, ceil_16k(nx_block_count)) so system27.apfs can never be touched
	 * while the entire rest of the partition (e.g. ~120 GiB) is available to /private/var (var_flash=ufs).
	 */
	if (is_ios && BLOCK_DARWIN_LAST == 0 && PLAT->name != NULL && memcmp(PLAT->name, "onyx", 5) == 0) {
		uint64_t min_blocks = (16ULL << 30) / 4096;
		uint64_t probe_lba = (bp->flags & BLOCK_PART_RAW_GPT) ? bp->start_lba : 0;
		uint32_t magic, bsize;
		uint64_t nx_blocks, wf;

		if (bp->flags & BLOCK_PART_UNIT) {
			why = "it is a whole logical unit";
		} else if (bp->block_size != 4096) {
			why = "its blocks are not 4096 bytes";
		} else if (bio->media->read_only) {
			why = "UEFI gives it out read only";
		} else if (bp->blocks < min_blocks) {
			why = "it is smaller than 16 GiB";
		} else if (EFI_ERROR(bio->read_blocks((efi_block_io *)bio, bio->media->media_id, probe_lba, 4096, own_probe_blk))) {
			why = "its block 0 could not be read";
		} else {
			flush_dcache((uint64_t)(uintptr_t)own_probe_blk, (uint64_t)(uintptr_t)own_probe_blk + 4096);
			magic = *(const uint32_t *)(own_probe_blk + 32);
			bsize = *(const uint32_t *)(own_probe_blk + 36);
			nx_blocks = *(const uint64_t *)(own_probe_blk + 40);
			if (magic != 0x4253584eu || bsize != 4096 || nx_blocks == 0 || nx_blocks >= bp->blocks) {
				why = "block 0 is not a valid APFS container (NXSB)";
			} else {
				wf = (nx_blocks + 3ULL) & ~3ULL;
				if (wf < (8ULL << 30) / 4096) {
					wf = (8ULL << 30) / 4096;
				}
				if (bp->blocks <= wf + 4096) {
					why = "no free space past system27.apfs";
				} else {
					block_write_first = wf;
					print("ufs: ios (LBA %d..%d, %d MB): NXSB %d blocks; writable from block %d (%d MB free)\n",
					    info->start_lba, info->end_lba, (bp->blocks * 4096) >> 20, nx_blocks,
					    wf, ((bp->blocks - wf) * 4096) >> 20);
					return 1;
				}
			}
		}
		print("ufs: ios: no write will be served: %s\n", why);
		return 0;
	}
	if (BLOCK_DARWIN_LAST == 0 || BLOCK_DARWIN_LAST < BLOCK_DARWIN_FIRST) {
		why = "this board's file does not say which partition that is (storage { })";
	} else if (memcmp(&info->type_guid, &PLAT->own.type, sizeof(efi_guid)) != 0) {
		why = "its type GUID is not the one it had";
	} else if (memcmp(&info->unique_guid, &PLAT->own.unique, sizeof(efi_guid)) != 0) {
		why = "its unique GUID is not the one it had";
	} else if (info->start_lba != BLOCK_DARWIN_FIRST || info->end_lba != BLOCK_DARWIN_LAST) {
		why = "it does not begin and end where it did";
	} else if (bp->unit != 0) {
		/* the first unit UEFI lists: this firmware's device paths say no logical unit number
		 * (device_path_print finds no 3.19 node), so bp->lun is 0xff for every unit */
		why = "it is not on the first logical unit";
	} else if (bp->block_size != 4096 || bp->blocks != BLOCK_DARWIN_LAST - BLOCK_DARWIN_FIRST + 1) {
		why = "its blocks are not what they were";
	} else if (bio->media->read_only) {
		why = "UEFI gives it out read only";
	}
	if (why != NULL) {
		print("ufs: darwin: no write will be served: %s\n", why);
		return 0;
	}
	block_write_first = BLOCK_WRITE_FIRST;
	print("ufs: darwin (LBA %d..%d of unit 0): its blocks from %d on may be written this run\n",
	    info->start_lba, info->end_lba, block_write_first);
	return 1;
}
