// SPDX-License-Identifier: GPL-2.0

#include <blk.h>
#include <bootm.h>
#include <cpu_func.h>
#include <env.h>
#include <fdtdec.h>
#include <init.h>
#include <lmb.h>
#include <log.h>
#include <malloc.h>
#include <memalign.h>
#include <part.h>
#include <vsprintf.h>
#include <asm/armv8/mmu.h>
#include <asm/barriers.h>
#include <asm/byteorder.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/system.h>
#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/string.h>
#if IS_ENABLED(CONFIG_SCSI)
#include <scsi.h>
#endif

#define INFRACFG_AO_BASE	0x10001000
#define MODULE_SW_CG_2_CLR	0xa8
#define INFRACFG_MD_PROT_CLR0	0x2a4
#define INFRACFG_MD_PROT_CLR1	0xb88
#define SSUSB_CG		BIT(1)

#define SPM_BASE		0x10006000
#define SPM_POWERON_CONFIG_EN	0x000
#define SPM_POWER_ON_VAL0	0x008
#define SPM_PWR_STATUS		0x16c
#define SPM_MD1_PWR_CON		0x300
#define SPM_MD_EXT_BUCK_ISO_CON	0x398
#define SPM_PROJECT_CODE	0x0b160001
#define SPM_SRCLKEN_O1_BIT	BIT(21)

/* BL31 rejects these SMCs once MTK_SIP_KERNEL_BOOT (0xc2000115) executes. */
#define MTK_SIP_BL_EMIMPU_CONTROL	0x82000415
#define MTK_SIP_BL_CCCI_CONTROL		0xc200040b
#define MTK_SIP_BL_SCP_CONTROL		0xc200040f

#define EMIMPU_REGION_SCP_DRAM		6
#define EMIMPU_REGION_SCP_SHARE		7
#define EMIMPU_REGION_MD_ROM		10
#define EMIMPU_REGION_MD_DSP_RO		11
#define EMIMPU_REGION_MD_DSP_RW		12
#define EMIMPU_REGION_MD_DRDI		13
#define EMIMPU_REGION_MD_RW		14
#define EMIMPU_REGION_MD_RW_RO		15
#define EMIMPU_REGION_MD_RO2		16
#define EMIMPU_REGION_WIFI_DMA		18
#define EMIMPU_REGION_MD_PAD		22
#define EMIMPU_REGION_MD_CONSYS_SMEM	23
#define EMIMPU_REGION_MD_C_SMEM		24
#define EMIMPU_REGION_MD_NC_SMEM	25
#define EMIMPU_REGION_CONNSYS_EMI	27

#define EMIMPU_DOM_NUM			16
#define EMIMPU_DOM_AP			0
#define EMIMPU_DOM_MD1			1
#define EMIMPU_DOM_CONN			2
#define EMIMPU_DOM_SCP			3
#define EMIMPU_DOM_MDHW			7
#define EMIMPU_DOM_MD_EXT		10

#define EMIMPU_NO_PROT			0U
#define EMIMPU_RO			4U
#define EMIMPU_FORBIDDEN		5U

#define SCP_SRAM_BASE			0x10500000UL
#define SCP_SRAM_SIZE			0x000c0000U
#define SCP_LOADER_SIZE			0x00002000U
#define SCP_FW_MAX_SIZE			0x00200000U
#define SCP_DRAM_OFFSET			0x00200000U
#define SCP_DRAM_MAX_SIZE		0x00100000U
#define SCP_CORE0_SW_RSTN		0x10730004UL
#define SCP_CORE1_SW_RSTN		0x10740004UL
#define SCP_SEC_CTRL0			0x107a5080UL
#define SCP_SEC_CTRL1			0x107a5084UL
#define SCP_SEC_CTRL2			0x107a5088UL
#define SCP_REG_INFO_LOADER_PA		0x04
#define SCP_REG_INFO_LOADER_SZ		0x08
#define SCP_REG_INFO_FW_PA		0x0c
#define SCP_REG_INFO_FW_SZ		0x10
#define SCP_REG_INFO_DRAM_PA		0x14
#define SCP_REG_INFO_DRAM_SZ		0x18
#define SCP_REG_INFO_DRAM_BACKUP_PA	0x1c
#define SCP_REG_INFO_SCPCTL		0x2c

#define MKIMG_MAGIC			0x58881688U
#define MKIMG_HDR_SIZE			0x200U
#define MKIMG_MAX_ENTRIES		32

#define MD_CHK_HDR_V3_SIZE		0x11cU
#define MD_CHK_HDR_V6_SIZE		0x200U
#define MD_CHK_HDR_MAGIC		"CHECK_HEADER"
#define MD_DSP_CHK_OFF_MEM_SIZE		0xac
#define MD_DSP_CHK_OFF_RO_SIZE		0xb0
#define MD_CHK_OFF_DSP_OFFSET		0xb8
#define MD_CHK_OFF_DSP_SIZE		0xbc
#define MD_CHK_OFF_REGION_NUM		0xc0
#define MD_CHK_OFF_REGIONS		0xc4
#define MD_CHK_OFF_DRDI_OFFSET		0x16c
#define MD_CHK_OFF_DRDI_SIZE		0x170
#define MD_CHK_OFF_DRDI_RT_OFFSET	0x174
#define MD_CHK_OFF_DRDI_RT_SIZE		0x178
#define MD_CHK_OFF_CONSYS_SIZE		0x180
#define MD_CHK_OFF_DRDI_VERSION		0x190
#define MD_DRDI_VERSION_V3		3U
#define MD_CHK_MPU_REGIONS		4
#define MD_C_SMEM_USIP_SIZE		0x60000U

#define CCCI_BL_BANK0_REMAP		1
#define CCCI_BL_BANK1_REMAP		2
#define CCCI_BL_BANK4_REMAP		3
#define CCCI_BL_LET_MD_GO		6
#define CCCI_BL_LOCK_HW_REMAP		8

#define MD_BANK4_SLOT_SIZE		SZ_32M

DECLARE_GLOBAL_DATA_PTR;

int print_cpuinfo(void)
{
	printk("CPU:   MediaTek Helio G99 (MT6789)\n");
	return 0;
}

int dram_init(void)
{
	int ret;

	ret = fdtdec_setup_mem_size_base();
	if (ret)
		return ret;

	// Fix ram_size to 2GB, above that things start to break
	gd->ram_size = get_ram_size((void *)gd->ram_base, SZ_2G);

	return 0;
}

phys_addr_t board_get_usable_ram_top(phys_size_t total_size)
{
	/* Keep relocation below wifi/ccci/SCP/atf-log no-map at 0xbf000000-0xc0000000 */
	return min_t(phys_addr_t, gd->ram_top, 0xbf000000);
}

void reset_cpu(void)
{
	psci_system_reset();
}

static int mt6789_set_load_addr(const char *name, phys_size_t size)
{
	phys_addr_t addr;
	int ret;

	ret = lmb_alloc_mem(LMB_MEM_ALLOC_ANY, SZ_2M, &addr, size, LMB_NONE);
	if (ret) {
		log_warning("Cannot reserve memory for %s\n", name);
		return ret;
	}

	return env_set_hex(name, addr);
}

static u32 mt6789_emimpu_pack_apc(const u8 apc[EMIMPU_DOM_NUM], int dgroup)
{
	u32 val = 0;
	int i;

	for (i = 0; i < 8; i++)
		val |= (u32)(apc[dgroup * 8 + i] & 0x7) << (i * 3);

	return val;
}

static int mt6789_emimpu_set_region(u32 region, phys_addr_t start,
				    phys_addr_t end,
				    const u8 apc[EMIMPU_DOM_NUM])
{
	struct arm_smccc_res res;
	u32 s, e;
	int dgroup;

	if (start >= end || (start & 0xffff) || (end & 0xffff)) {
		log_warning("EMIMPU region %u unaligned: 0x%llx-0x%llx\n",
			    region, (unsigned long long)start, (unsigned long long)end);
		return -EINVAL;
	}

	s = (((u64)start >> 16) & 0xffffff) | (region << 24);
	e = ((u64)end >> 16) & 0xffffff;

	/* EL3 commits the EMI MPU region when dgroup 0 is programmed last. */
	for (dgroup = 1; dgroup >= 0; dgroup--) {
		u32 apc_val = mt6789_emimpu_pack_apc(apc, dgroup);

		arm_smccc_smc(MTK_SIP_BL_EMIMPU_CONTROL, 0, s,
			      e | ((u32)dgroup << 24), apc_val, 0, 0, 0, &res);
		if (res.a0) {
			log_warning("EMIMPU region %u dgroup%d failed: %ld\n",
				    region, dgroup, (long)res.a0);
			return -EIO;
		}
	}

	return 0;
}

static void mt6789_emimpu_init_consys(void)
{
	const void *fdt = gd->fdt_blob;
	int rsv, node;

	if (!fdt)
		return;

	rsv = fdt_subnode_offset(fdt, 0, "reserved-memory");
	if (rsv < 0)
		return;

	fdt_for_each_subnode(node, fdt, rsv) {
		const char *name = fdt_get_name(fdt, node, NULL);
		u8 apc[EMIMPU_DOM_NUM];
		fdt_addr_t addr;
		fdt_size_t size;
		u32 region;

		memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
		if (!fdt_node_check_compatible(fdt, node,
					       "mediatek,consys_emi_reserved")) {
			region = EMIMPU_REGION_CONNSYS_EMI;
			apc[EMIMPU_DOM_AP] = EMIMPU_NO_PROT;
			apc[EMIMPU_DOM_CONN] = EMIMPU_NO_PROT;
			apc[EMIMPU_DOM_SCP] = EMIMPU_NO_PROT;
		} else if (name && strstr(name, "wifi-reserve-memory")) {
			region = EMIMPU_REGION_WIFI_DMA;
			apc[EMIMPU_DOM_AP] = EMIMPU_NO_PROT;
			apc[EMIMPU_DOM_CONN] = EMIMPU_NO_PROT;
		} else {
			continue;
		}

		addr = fdtdec_get_addr_size_auto_parent(fdt, rsv, node, "reg",
							0, &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			continue;

		mt6789_emimpu_set_region(region, addr, addr + size, apc);
	}
}

#if IS_ENABLED(CONFIG_BLK) && IS_ENABLED(CONFIG_PARTITIONS)

struct mtk_mkimg_hdr {
	__le32 magic;
	__le32 dsize;
	char name[32];
	__le32 maddr;
	__le32 mode;
	__le32 ext_magic;
	__le32 hdr_size;
	__le32 hdr_version;
	__le32 img_type;
	__le32 img_list_end;
	__le32 align_size;
	__le32 dsize_extend;
	__le32 maddr_extend;
} __packed;

struct mtk_lk_tag_v1 {
	char name[16];
	u32 data_off;
	u32 data_sz;
	u32 next_off;
} __packed;

struct mt6789_mem_range {
	phys_addr_t start;
	phys_size_t size;
};

static bool mt6789_find_rsv_mem(const char *compat, phys_addr_t *addr_out,
				phys_size_t *size_out)
{
	const void *fdt = gd->fdt_blob;
	int rsv, node;

	if (!fdt)
		return false;

	rsv = fdt_subnode_offset(fdt, 0, "reserved-memory");
	if (rsv < 0)
		return false;

	fdt_for_each_subnode(node, fdt, rsv) {
		fdt_addr_t addr;
		fdt_size_t size;

		if (fdt_node_check_compatible(fdt, node, compat))
			continue;

		addr = fdtdec_get_addr_size_auto_parent(fdt, rsv, node, "reg",
							0, &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			continue;

		*addr_out = addr;
		*size_out = size;
		return true;
	}

	return false;
}

static struct blk_desc *mt6789_get_root_blk(void)
{
	struct blk_desc *desc = NULL;
	const char *rootdev = env_get("rootdev");
	char ifname[16] = "scsi";
	char devstr[16] = "2";
	int ret;

	if (rootdev && rootdev[0]) {
		const char *sp = strchr(rootdev, ' ');

		if (sp && sp > rootdev && (size_t)(sp - rootdev) < sizeof(ifname)) {
			size_t iflen = sp - rootdev;

			memcpy(ifname, rootdev, iflen);
			ifname[iflen] = '\0';
			while (*sp == ' ')
				sp++;
			if (*sp) {
				strncpy(devstr, sp, sizeof(devstr) - 1);
				devstr[sizeof(devstr) - 1] = '\0';
			}
		}
	}

	ret = blk_get_device_by_str(ifname, devstr, &desc);
	if (ret >= 0 && desc)
		return desc;

#if IS_ENABLED(CONFIG_SCSI)
	if (!strcmp(ifname, "scsi")) {
		scsi_scan(false);
		ret = blk_get_device_by_str(ifname, devstr, &desc);
		if (ret >= 0 && desc)
			return desc;
	}
#endif

	return NULL;
}

static int mt6789_find_part(struct blk_desc *desc, const char *base,
			    const char *alt, struct disk_partition *info)
{
	const char *slot = env_get("slot_suffix");
	char name[64];

	if (slot && slot[0]) {
		snprintf(name, sizeof(name), "%s%s", base, slot);
		if (part_get_info_by_name(desc, name, info) >= 0)
			return 0;
	}

	if (part_get_info_by_name(desc, base, info) >= 0)
		return 0;

	if (alt && part_get_info_by_name(desc, alt, info) >= 0)
		return 0;

	return -ENOENT;
}

/* Bounce through a DMA-aligned buffer: MKIMG headers are 512B on 4KiB UFS LUNs. */
static int mt6789_part_read(struct blk_desc *desc,
			    const struct disk_partition *info,
			    u64 off, void *dst, size_t len)
{
	u64 part_bytes;
	size_t blksz, chunk_bytes;
	lbaint_t chunk_blks;
	u8 *bounce;
	u8 *out = dst;

	if (!len)
		return 0;

	blksz = desc->blksz;
	if (!blksz)
		return -EINVAL;

	part_bytes = (u64)info->size * blksz;
	if (off > part_bytes || len > part_bytes - off)
		return -EINVAL;

	chunk_bytes = max_t(size_t, blksz, SZ_64K);
	chunk_bytes = ALIGN(chunk_bytes, blksz);
	bounce = memalign(ARCH_DMA_MINALIGN, chunk_bytes);
	if (!bounce) {
		chunk_bytes = blksz;
		bounce = memalign(ARCH_DMA_MINALIGN, chunk_bytes);
		if (!bounce)
			return -ENOMEM;
	}
	chunk_blks = chunk_bytes / blksz;

	while (len) {
		lbaint_t lba = info->start + (lbaint_t)(off / blksz);
		size_t in_blk = (size_t)(off % blksz);
		size_t need_bytes = in_blk + len;
		lbaint_t need_blks = (lbaint_t)((need_bytes + blksz - 1) / blksz);
		lbaint_t nblks = min(need_blks, chunk_blks);
		size_t avail, take;

		if (blk_dread(desc, lba, nblks, bounce) != nblks) {
			free(bounce);
			return -EIO;
		}

		avail = (size_t)nblks * blksz - in_blk;
		take = min(len, avail);
		memcpy(out, bounce + in_blk, take);

		out += take;
		off += take;
		len -= take;
	}

	free(bounce);
	return 0;
}

static int mt6789_mkimg_load(struct blk_desc *desc,
			     const struct disk_partition *info,
			     const char *img_name, void *dst, size_t max_len)
{
	u64 part_bytes = (u64)info->size * desc->blksz;
	u64 off = 0;
	int i;

	for (i = 0; i < MKIMG_MAX_ENTRIES && off + MKIMG_HDR_SIZE <= part_bytes; i++) {
		struct mtk_mkimg_hdr hdr;
		u32 dsize, align;
		int ret;

		ret = mt6789_part_read(desc, info, off, &hdr, sizeof(hdr));
		if (ret)
			return ret;

		if (le32_to_cpu(hdr.magic) != MKIMG_MAGIC)
			break;

		dsize = le32_to_cpu(hdr.dsize);
		align = le32_to_cpu(hdr.align_size);
		if (!align || (align & (align - 1)))
			align = 16;

		if (!strncmp(hdr.name, img_name, sizeof(hdr.name))) {
			if (!dsize || dsize > max_len)
				return -ENOSPC;

			ret = mt6789_part_read(desc, info, off + MKIMG_HDR_SIZE,
					       dst, dsize);
			if (ret)
				return ret;

			return (int)dsize;
		}

		off += MKIMG_HDR_SIZE + ALIGN((u64)dsize, (u64)align);
	}

	return -ENOENT;
}

static void mt6789_io_zero32(unsigned long addr, size_t len)
{
	size_t off;

	for (off = 0; off < len; off += 4)
		writel(0, addr + off);
}

static void mt6789_io_copy32(unsigned long dst, const void *src, size_t len)
{
	const u32 *s = src;
	size_t off;

	for (off = 0; off < len; off += 4, s++)
		writel(*s, dst + off);
}

static void mt6789_scp_sram_power_on(void)
{
	static const unsigned long l2tcm_regs[] = {
		0x107210c0, 0x107210c4, 0x107210c8, 0x107210cc,
		0x10721080, 0x10721084, 0x1072102c,
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(l2tcm_regs); i++) {
		u32 val = 0x7fffffff;

		while (val) {
			writel(val, l2tcm_regs[i]);
			val >>= 1;
		}
		writel(0, l2tcm_regs[i]);
	}
}

static void mt6789_scp_init(struct blk_desc *desc)
{
	struct disk_partition part;
	struct arm_smccc_res res;
	phys_addr_t scp_pa, share_pa = 0;
	phys_size_t scp_sz, share_sz = 0;
	int fw_sz, dram_sz;
	u32 dram_size = 0, dram_backup_pa = 0;
	u8 *scp_va;

	if (!mt6789_find_rsv_mem("mediatek,SCP-reserved", &scp_pa, &scp_sz))
		return;

	if (scp_sz < SCP_DRAM_OFFSET + SCP_DRAM_MAX_SIZE) {
		log_warning("SCP-reserved too small: 0x%llx\n", (unsigned long long)scp_sz);
		return;
	}

	if (mt6789_find_part(desc, "scp", "scp1", &part))
		return;

	scp_va = (u8 *)(uintptr_t)scp_pa;

	arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 2, scp_pa, scp_sz,
		      0, 0, 0, 0, &res);

	writel(1, SCP_CORE0_SW_RSTN);
	writel(1, SCP_CORE1_SW_RSTN);

	mt6789_scp_sram_power_on();
	mt6789_io_zero32(SCP_SRAM_BASE, SCP_SRAM_SIZE);

	fw_sz = mt6789_mkimg_load(desc, &part, "tinysys-scp-RV55_A",
				  scp_va, SCP_FW_MAX_SIZE);
	if (fw_sz <= 0) {
		log_warning("SCP: failed to load tinysys-scp-RV55_A (%d)\n",
			    fw_sz);
		return;
	}

	dram_sz = mt6789_mkimg_load(desc, &part, "tinysys-scp-RV55_A_dram",
				    scp_va + SCP_DRAM_OFFSET,
				    SCP_DRAM_MAX_SIZE);
	if (dram_sz > 0) {
		u32 backup_off = ALIGN((u32)dram_sz, 0x400U);

		dram_size = (u32)dram_sz;
		if ((u64)SCP_DRAM_OFFSET + backup_off + dram_size <= scp_sz) {
			memcpy(scp_va + SCP_DRAM_OFFSET + backup_off,
			       scp_va + SCP_DRAM_OFFSET, dram_size);
			dram_backup_pa = (u32)(scp_pa + SCP_DRAM_OFFSET +
					       backup_off);
		}
	}

	/* SCP SRAM is mapped MT_DEVICE_NGNRNE; avoid unaligned memcpy(). */
	mt6789_io_copy32(SCP_SRAM_BASE, scp_va, SCP_LOADER_SIZE);

	writel((u32)scp_pa, SCP_SRAM_BASE + SCP_REG_INFO_LOADER_PA);
	writel(SCP_LOADER_SIZE, SCP_SRAM_BASE + SCP_REG_INFO_LOADER_SZ);
	writel((u32)(scp_pa + SCP_LOADER_SIZE), SCP_SRAM_BASE + SCP_REG_INFO_FW_PA);
	writel(min_t(u32, (u32)fw_sz, SCP_SRAM_SIZE),
	       SCP_SRAM_BASE + SCP_REG_INFO_FW_SZ);
	writel((u32)(scp_pa + SCP_DRAM_OFFSET), SCP_SRAM_BASE + SCP_REG_INFO_DRAM_PA);
	writel(dram_size, SCP_SRAM_BASE + SCP_REG_INFO_DRAM_SZ);
	writel(dram_backup_pa, SCP_SRAM_BASE + SCP_REG_INFO_DRAM_BACKUP_PA);
	writel(0, SCP_SRAM_BASE + SCP_REG_INFO_SCPCTL);

	/* Flush before EL3 validates DRAM and EMI MPU restricts AP access. */
	flush_dcache_range((unsigned long)scp_pa,
			   (unsigned long)(scp_pa + scp_sz));

	arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 1, scp_pa + SCP_DRAM_OFFSET,
		      dram_size, 0, 0, 0, 0, &res);
	arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 3, 0, 0, 0, 0, 0, 0, &res);

	dsb();
	writel(0x11111011, SCP_SEC_CTRL0);
	writel(1, SCP_SEC_CTRL1);
	writel(0, SCP_SEC_CTRL2);

	arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 4, 0, 0, 0, 0, 0, 0, &res);
	arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 5, 0, 0, 0, 0, 0, 0, &res);

	{
		u8 apc[EMIMPU_DOM_NUM];

		memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
		apc[EMIMPU_DOM_AP] = EMIMPU_NO_PROT;
		apc[EMIMPU_DOM_SCP] = EMIMPU_NO_PROT;

		mt6789_emimpu_set_region(EMIMPU_REGION_SCP_DRAM, scp_pa,
					 scp_pa + scp_sz, apc);

		if (mt6789_find_rsv_mem("mediatek,reserve-memory-scp_share",
					&share_pa, &share_sz)) {
			arm_smccc_smc(MTK_SIP_BL_SCP_CONTROL, 0, share_pa,
				      share_sz, 0, 0, 0, 0, &res);
			mt6789_emimpu_set_region(EMIMPU_REGION_SCP_SHARE,
						 share_pa, share_pa + share_sz,
						 apc);
		}
	}

	log_info("SCP: loaded fw=0x%x dram=0x%x at 0x%llx\n",
		 fw_sz, dram_size, (unsigned long long)scp_pa);
}

static int mt6789_ccci_bl_smc(u32 subop, u64 a2, u64 a3, u64 a4)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_BL_CCCI_CONTROL, subop, a2, a3, a4,
		      0, 0, 0, &res);
	if ((long)res.a0 == -15L) {
		log_warning("CCCI BL SMC subop %u failed\n", subop);
		return -EIO;
	}

	return 0;
}

static int mt6789_md_bank4_remap(phys_addr_t base, u32 start_slot, u32 num_slots)
{
	u32 i;

	if (base & (MD_BANK4_SLOT_SIZE - 1)) {
		log_warning("CCCI: Bank4 base 0x%llx not 32M aligned\n",
			    (unsigned long long)base);
		return -EINVAL;
	}

	for (i = 0; i < num_slots; i++) {
		u64 addr = (u64)base + (u64)i * MD_BANK4_SLOT_SIZE;
		int ret;

		ret = mt6789_ccci_bl_smc(CCCI_BL_BANK4_REMAP,
					 lower_32_bits(addr),
					 upper_32_bits(addr),
					 start_slot + i);
		if (ret)
			return ret;
	}

	return 0;
}

static u32 mt6789_get_le32(const u8 *buf, size_t off)
{
	__le32 val;

	memcpy(&val, buf + off, sizeof(val));
	return le32_to_cpu(val);
}

struct md_seg {
	u32 start;
	u32 end;
};

/*
 * The parts of [start, end) inside the md_mem_usage blocks LK kept, which
 * @keep lists sorted and as offsets from the MD base. LK hands only the
 * larger paddings back to Linux; the small ones it keeps stay inside the
 * MD regions, so each region needs one or two MPU regions, not one per
 * padding.
 */
static int mt6789_md_region_segs(u32 start, u32 end, const struct md_seg *keep,
				 int keep_cnt, struct md_seg *out, int max_out)
{
	int i, cnt = 0;

	for (i = 0; i < keep_cnt; i++) {
		u32 s = max(start, keep[i].start);
		u32 e = min(end, keep[i].end);

		if (s >= e)
			continue;
		if (cnt && out[cnt - 1].end == s) {
			out[cnt - 1].end = e;
			continue;
		}
		if (cnt == max_out)
			return -ENOSPC;
		out[cnt].start = s;
		out[cnt].end = e;
		cnt++;
	}

	return cnt;
}

static bool mt6789_md_parse_dsp_hdr(const u8 *dsp_va, int load_sz, u32 dsp_sz,
				    u32 *ro_sz_out, u32 *mem_sz_out)
{
	u32 tail_sz, ro_sz, mem_sz;
	const u8 *hdr;

	if (load_sz < (int)MD_CHK_HDR_V3_SIZE || (load_sz & 3))
		return false;

	tail_sz = mt6789_get_le32(dsp_va, (size_t)load_sz - 4);
	if (tail_sz != MD_CHK_HDR_V3_SIZE)
		return false;

	hdr = dsp_va + load_sz - MD_CHK_HDR_V3_SIZE;
	if (memcmp(hdr, MD_CHK_HDR_MAGIC, strlen(MD_CHK_HDR_MAGIC)))
		return false;

	mem_sz = mt6789_get_le32(hdr, MD_DSP_CHK_OFF_MEM_SIZE);
	ro_sz = mt6789_get_le32(hdr, MD_DSP_CHK_OFF_RO_SIZE);
	if (!mem_sz || ro_sz > mem_sz || mem_sz > dsp_sz)
		return false;

	*ro_sz_out = ro_sz;
	*mem_sz_out = mem_sz;
	return true;
}

static void mt6789_md_apply_mpu(phys_addr_t md_base, phys_size_t md_span,
				const u8 *chk_hdr, const struct md_seg *keep,
				int keep_cnt, u32 dsp_off,
				u32 dsp_ro_sz, u32 dsp_mem_sz,
				phys_addr_t c_pa, phys_size_t c_sz,
				phys_addr_t nc_pa, phys_size_t nc_sz)
{
	/* Matches LK apply_md_mpu_region_setting(): idx 1 -> MPU 16, idx 3 -> MPU 14. */
	static const struct {
		u32 region;
		u8 md1_perm;
		u8 mdhw_perm;
	} reg_map[MD_CHK_MPU_REGIONS] = {
		[0] = { EMIMPU_REGION_MD_ROM,   EMIMPU_RO,      EMIMPU_RO      },
		[1] = { EMIMPU_REGION_MD_RO2,   EMIMPU_RO,      EMIMPU_NO_PROT },
		[2] = { EMIMPU_REGION_MD_RW_RO, EMIMPU_NO_PROT, EMIMPU_RO      },
		[3] = { EMIMPU_REGION_MD_RW,    EMIMPU_NO_PROT, EMIMPU_NO_PROT },
	};
	u8 apc[EMIMPU_DOM_NUM];
	bool pad_region_used = false;
	u32 region_num, drdi_rt_off, drdi_rt_sz, consys_sz, i;

	region_num = mt6789_get_le32(chk_hdr, MD_CHK_OFF_REGION_NUM);
	if (region_num > MD_CHK_MPU_REGIONS)
		region_num = MD_CHK_MPU_REGIONS;

	for (i = 0; i < region_num; i++) {
		struct md_seg segs[2];
		u32 off = mt6789_get_le32(chk_hdr, MD_CHK_OFF_REGIONS + i * 8);
		u32 sz = mt6789_get_le32(chk_hdr,
					 MD_CHK_OFF_REGIONS + i * 8 + 4);
		int s, nseg;

		if (!sz)
			continue;

		nseg = mt6789_md_region_segs(off, off + sz, keep, keep_cnt,
					     segs, ARRAY_SIZE(segs));
		if (nseg < 0) {
			log_warning("CCCI: MD region %u needs too many MPU regions\n",
				    i);
			continue;
		}
		for (s = 0; s < nseg; s++) {
			u32 mpu_reg;

			if (s == 0) {
				mpu_reg = reg_map[i].region;
			} else if (!pad_region_used) {
				mpu_reg = EMIMPU_REGION_MD_PAD;
				pad_region_used = true;
			} else {
				log_warning("CCCI: no spare MPU region for MD idx %u seg %d\n",
					    i, s);
				break;
			}

			memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
			apc[EMIMPU_DOM_MD1] = reg_map[i].md1_perm;
			apc[EMIMPU_DOM_MDHW] = reg_map[i].mdhw_perm;

			mt6789_emimpu_set_region(mpu_reg,
						 md_base + segs[s].start,
						 md_base + segs[s].end, apc);
		}
	}

	if (dsp_ro_sz) {
		memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
		apc[EMIMPU_DOM_MD1] = EMIMPU_RO;
		apc[EMIMPU_DOM_MDHW] = EMIMPU_RO;
		mt6789_emimpu_set_region(EMIMPU_REGION_MD_DSP_RO,
					 md_base + dsp_off,
					 md_base + dsp_off + dsp_ro_sz, apc);
	}

	if (dsp_mem_sz > dsp_ro_sz) {
		memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
		apc[EMIMPU_DOM_MD1] = EMIMPU_NO_PROT;
		apc[EMIMPU_DOM_MDHW] = EMIMPU_NO_PROT;
		mt6789_emimpu_set_region(EMIMPU_REGION_MD_DSP_RW,
					 md_base + dsp_off + dsp_ro_sz,
					 md_base + dsp_off + dsp_mem_sz, apc);
	}

	drdi_rt_off = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_RT_OFFSET);
	drdi_rt_sz = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_RT_SIZE);
	if (drdi_rt_sz && (u64)drdi_rt_off + drdi_rt_sz <= md_span) {
		memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
		apc[EMIMPU_DOM_MD1] = EMIMPU_NO_PROT;
		apc[EMIMPU_DOM_MDHW] = EMIMPU_RO;
		mt6789_emimpu_set_region(EMIMPU_REGION_MD_DRDI,
					 md_base + drdi_rt_off,
					 md_base + drdi_rt_off + drdi_rt_sz,
					 apc);
	}

	memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
	apc[EMIMPU_DOM_AP] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_MD1] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_MDHW] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_MD_EXT] = EMIMPU_NO_PROT;
	mt6789_emimpu_set_region(EMIMPU_REGION_MD_C_SMEM, c_pa, c_pa + c_sz,
				 apc);

	/* LK c_smem_ref_tbl places CONSYS right before the fixed 384KiB USIP tail. */
	consys_sz = mt6789_get_le32(chk_hdr, MD_CHK_OFF_CONSYS_SIZE);
	if (consys_sz && !(consys_sz & 0xffff) &&
	    c_sz >= (phys_size_t)consys_sz + MD_C_SMEM_USIP_SIZE) {
		phys_addr_t consys_pa = c_pa + c_sz - MD_C_SMEM_USIP_SIZE - consys_sz;

		if (!(consys_pa & 0xffff)) {
			memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
			apc[EMIMPU_DOM_AP] = EMIMPU_RO;
			apc[EMIMPU_DOM_MD1] = EMIMPU_NO_PROT;
			apc[EMIMPU_DOM_CONN] = EMIMPU_NO_PROT;
			apc[EMIMPU_DOM_MDHW] = EMIMPU_NO_PROT;
			mt6789_emimpu_set_region(EMIMPU_REGION_MD_CONSYS_SMEM,
						 consys_pa,
						 consys_pa + consys_sz, apc);
		}
	}

	memset(apc, EMIMPU_FORBIDDEN, sizeof(apc));
	apc[EMIMPU_DOM_AP] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_MD1] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_SCP] = EMIMPU_NO_PROT;
	apc[EMIMPU_DOM_MDHW] = EMIMPU_NO_PROT;
	mt6789_emimpu_set_region(EMIMPU_REGION_MD_NC_SMEM, nc_pa, nc_pa + nc_sz,
				 apc);
}

static void mt6789_md_write_tags(phys_addr_t tag_pa, phys_size_t tag_sz,
				 const u8 *chk_hdr)
{
	struct mtk_lk_tag_v1 tag;
	size_t clear_sz = min_t(size_t, tag_sz, SZ_4K);
	u8 *tag_va = (u8 *)(uintptr_t)tag_pa;

	if (!tag_pa || tag_sz < sizeof(tag) + MD_CHK_HDR_V6_SIZE)
		return;

	memset(tag_va, 0, clear_sz);
	memset(&tag, 0, sizeof(tag));
	strncpy(tag.name, "md1_chk", sizeof(tag.name) - 1);
	tag.data_off = sizeof(tag);
	tag.data_sz = MD_CHK_HDR_V6_SIZE;
	tag.next_off = 0;

	memcpy(tag_va, &tag, sizeof(tag));
	memcpy(tag_va + sizeof(tag), chk_hdr, MD_CHK_HDR_V6_SIZE);

	flush_dcache_range((unsigned long)tag_pa,
			   (unsigned long)(tag_pa + clear_sz));
}

static int mt6789_md_power_on(void)
{
	int tries;

	writel(SPM_PROJECT_CODE, SPM_BASE + SPM_POWERON_CONFIG_EN);
	writel(readl(SPM_BASE + SPM_POWER_ON_VAL0) | SPM_SRCLKEN_O1_BIT,
	       SPM_BASE + SPM_POWER_ON_VAL0);
	writel(readl(SPM_BASE + SPM_MD_EXT_BUCK_ISO_CON) & ~0x3U,
	       SPM_BASE + SPM_MD_EXT_BUCK_ISO_CON);
	writel(readl(SPM_BASE + SPM_MD1_PWR_CON) | BIT(0),
	       SPM_BASE + SPM_MD1_PWR_CON);
	writel(readl(SPM_BASE + SPM_MD1_PWR_CON) | BIT(2),
	       SPM_BASE + SPM_MD1_PWR_CON);

	for (tries = 0; tries < 10000; tries++) {
		if (readl(SPM_BASE + SPM_PWR_STATUS) & BIT(0))
			break;
		udelay(10);
	}
	if (tries == 10000) {
		log_warning("CCCI: MD1 MTCMOS power-on timeout (pwr_sta=0x%x)\n",
			    readl(SPM_BASE + SPM_PWR_STATUS));
		return -ETIMEDOUT;
	}

	writel(0x8401, INFRACFG_AO_BASE + INFRACFG_MD_PROT_CLR1);
	writel(0x80, INFRACFG_AO_BASE + INFRACFG_MD_PROT_CLR0);

	return 0;
}

static void mt6789_modem_init(struct blk_desc *desc)
{
	const void *fdt = gd->fdt_blob;
	struct disk_partition part;
	struct mt6789_mem_range md_blocks[8];
	size_t md_block_cnt = 0, i;
	phys_addr_t md_base = (phys_addr_t)-1, md_end = 0;
	phys_addr_t c_pa = 0, nc_pa = 0, tag_pa = 0;
	phys_size_t c_sz = 0, nc_sz = 0, tag_sz = 0, md_span;
	u8 chk_hdr[MD_CHK_HDR_V6_SIZE];
	struct md_seg keep[ARRAY_SIZE(md_blocks) + 1];
	int keep_cnt = 0;
	__le32 tail_le;
	u32 tail_sz, dsp_off, dsp_sz, dsp_ro_sz = 0, dsp_mem_sz = 0;
	u32 drdi_ver, drdi_off, drdi_sz, drdi_rt_off, drdi_rt_sz;
	bool dsp_loaded = false, drdi_loaded = false;
	int rsv, node, rom_sz, ret;

	if (!fdt)
		return;

	rsv = fdt_subnode_offset(fdt, 0, "reserved-memory");
	if (rsv < 0)
		return;

	fdt_for_each_subnode(node, fdt, rsv) {
		fdt_addr_t addr;
		fdt_size_t size;

		if (fdt_node_check_compatible(fdt, node,
					      "mediatek,md_mem_usage"))
			continue;

		addr = fdtdec_get_addr_size_auto_parent(fdt, rsv, node, "reg",
							0, &size, false);
		if (addr == FDT_ADDR_T_NONE || !size)
			continue;

		if (addr < md_base)
			md_base = addr;
		if (addr + size > md_end)
			md_end = addr + size;
		if (md_block_cnt < ARRAY_SIZE(md_blocks)) {
			md_blocks[md_block_cnt].start = addr;
			md_blocks[md_block_cnt].size = size;
			md_block_cnt++;
		}
	}

	if (!md_block_cnt || md_base >= md_end)
		return;

	if (!mt6789_find_rsv_mem("mediatek,ap_md_c_smem", &c_pa, &c_sz) ||
	    !mt6789_find_rsv_mem("mediatek,ap_md_nc_smem", &nc_pa, &nc_sz))
		return;

	mt6789_find_rsv_mem("mediatek,ccci_tag_mem", &tag_pa, &tag_sz);

	if (mt6789_find_part(desc, "md1img", NULL, &part))
		return;

	md_span = md_end - md_base;
	rom_sz = mt6789_mkimg_load(desc, &part, "md1rom",
				   (void *)(uintptr_t)md_base, md_span);
	if (rom_sz < (int)MD_CHK_HDR_V6_SIZE || (rom_sz & 3)) {
		log_warning("CCCI: failed to load md1rom (%d)\n", rom_sz);
		return;
	}

	memcpy(&tail_le, (const u8 *)(uintptr_t)(md_base + rom_sz - 4),
	       sizeof(tail_le));
	tail_sz = le32_to_cpu(tail_le);
	if (tail_sz != MD_CHK_HDR_V6_SIZE) {
		log_warning("CCCI: unsupported md_check_header size 0x%x\n",
			    tail_sz);
		return;
	}

	memcpy(chk_hdr,
	       (const u8 *)(uintptr_t)(md_base + rom_sz - MD_CHK_HDR_V6_SIZE),
	       MD_CHK_HDR_V6_SIZE);
	if (memcmp(chk_hdr, MD_CHK_HDR_MAGIC, strlen(MD_CHK_HDR_MAGIC))) {
		log_warning("CCCI: invalid md_check_header magic\n");
		return;
	}

	dsp_off = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DSP_OFFSET);
	dsp_sz = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DSP_SIZE);
	if (dsp_off && dsp_sz && (u64)dsp_off + dsp_sz <= md_span) {
		u8 *dsp_va = (u8 *)(uintptr_t)(md_base + dsp_off);

		ret = mt6789_mkimg_load(desc, &part, "md1dsp", dsp_va, dsp_sz);
		if (ret > 0) {
			dsp_loaded = true;
			if (!mt6789_md_parse_dsp_hdr(dsp_va, ret, dsp_sz,
						     &dsp_ro_sz, &dsp_mem_sz))
				log_warning("CCCI: invalid md1dsp check header\n");
		} else {
			log_warning("CCCI: optional md1dsp not loaded (%d)\n",
				    ret);
		}
	}

	drdi_ver = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_VERSION);
	drdi_off = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_OFFSET);
	drdi_sz = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_SIZE);
	drdi_rt_off = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_RT_OFFSET);
	drdi_rt_sz = mt6789_get_le32(chk_hdr, MD_CHK_OFF_DRDI_RT_SIZE);
	if (drdi_ver != MD_DRDI_VERSION_V3 &&
	    drdi_rt_off && drdi_rt_sz &&
	    drdi_off && drdi_sz && (u64)drdi_off + drdi_sz <= md_span) {
		ret = mt6789_mkimg_load(desc, &part, "md1drdi",
					(void *)(uintptr_t)(md_base + drdi_off),
					drdi_sz);
		if (ret > 0)
			drdi_loaded = true;
	}

	/* MD1 fetches are non-coherent; flush before EMI MPU locks regions. */
	for (i = 0; i < md_block_cnt; i++) {
		unsigned long s = (unsigned long)md_blocks[i].start;
		unsigned long e = s + (unsigned long)md_blocks[i].size;

		flush_dcache_range(s, e);
	}

	mt6789_md_write_tags(tag_pa, tag_sz, chk_hdr);

	if (mt6789_ccci_bl_smc(CCCI_BL_BANK0_REMAP, lower_32_bits(md_base),
			       upper_32_bits(md_base), 0) ||
	    mt6789_ccci_bl_smc(CCCI_BL_BANK1_REMAP, lower_32_bits(md_base),
			       upper_32_bits(md_base), 0))
		return;

	/* Bank4 slots 4..7 intentionally overwrite the upper half of the NC range. */
	if (mt6789_md_bank4_remap(nc_pa, 0, 8) ||
	    mt6789_md_bank4_remap(c_pa, 4, 4))
		return;

	/*
	 * MD regions take the blocks LK kept, in address order, without the
	 * DSP, which has regions of its own.
	 */
	for (i = 0; i < md_block_cnt; i++) {
		u32 s = md_blocks[i].start - md_base;
		u32 e = s + md_blocks[i].size;

		if (dsp_sz && s < dsp_off + dsp_sz && e > dsp_off) {
			if (s < dsp_off)
				keep[keep_cnt++] = (struct md_seg){ s, dsp_off };
			if (e > dsp_off + dsp_sz)
				keep[keep_cnt++] = (struct md_seg){ dsp_off + dsp_sz, e };
		} else {
			keep[keep_cnt++] = (struct md_seg){ s, e };
		}
	}
	for (i = 1; i < keep_cnt; i++) {
		struct md_seg t = keep[i];
		int j = i;

		for (; j > 0 && keep[j - 1].start > t.start; j--)
			keep[j] = keep[j - 1];
		keep[j] = t;
	}

	mt6789_md_apply_mpu(md_base, md_span, chk_hdr, keep, keep_cnt, dsp_off,
			    dsp_ro_sz, dsp_mem_sz, c_pa, c_sz, nc_pa, nc_sz);

	if (mt6789_ccci_bl_smc(CCCI_BL_LOCK_HW_REMAP, 0, 0, 0))
		return;

	if (mt6789_md_power_on())
		return;

	/* Kernel mtk_ccci_park_md() expects MD1 to reach BROM PASS before Linux boots. */
	mt6789_ccci_bl_smc(CCCI_BL_LET_MD_GO, 1, 0, 0);

	log_info("CCCI: MD1 loaded rom=0x%x dsp=%d drdi=%d at 0x%llx\n",
		 rom_sz, dsp_loaded, drdi_loaded, (unsigned long long)md_base);
}

void board_quiesce_devices(void)
{
	static bool coproc_inited;
	struct blk_desc *desc;

	if (coproc_inited)
		return;
	coproc_inited = true;

	desc = mt6789_get_root_blk();
	if (!desc)
		return;

	mt6789_scp_init(desc);
	mt6789_modem_init(desc);
}

#endif /* CONFIG_BLK && CONFIG_PARTITIONS */

int board_late_init(void)
{
	/* clk-mt6789 is not built yet: open the SSUSB gate for fastboot */
	writel(SSUSB_CG, INFRACFG_AO_BASE + MODULE_SW_CG_2_CLR);

	mt6789_emimpu_init_consys();

	/* lmb already holds U-Boot and the DT reserved-memory regions */
	mt6789_set_load_addr("kernel_addr_r", SZ_128M);
	mt6789_set_load_addr("ramdisk_addr_r", SZ_128M);

#ifdef CONFIG_FASTBOOT_BUF_SIZE
	/* bootm parses Android boot images from ${loadaddr} */
	if (!mt6789_set_load_addr("fastboot_addr_r", CONFIG_FASTBOOT_BUF_SIZE))
		env_set("loadaddr", env_get("fastboot_addr_r"));
#endif

	return 0;
}

static struct mm_region vicky_mem_map[] = {
	{
		/* Peripheral region */
		.virt = 0x00000000UL,
		.phys = 0x00000000UL,
		.size = 0x40000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
		PTE_BLOCK_NON_SHARE |
		PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	},
	{
		/* DRAM region 0 */
		.virt = 0x040000000UL,
		.phys = 0x040000000UL,
		.size = 0x026f00000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE
	},
	{
		/* TEE Reserved 0 */
		.virt = 0x70000000UL,
		.phys = 0x70000000UL,
		.size = 0x04600000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
		PTE_BLOCK_NON_SHARE |
		PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	},
	{
		/* DRAM region 1 */
		.virt = 0x70000000UL,
		.phys = 0x70000000UL,
		.size = 0x08000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE
	},
	{
		/* TEE Reserved 1 */
		.virt = 0x7de00000UL,
		.phys = 0x7de00000UL,
		.size = 0x00800000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
		PTE_BLOCK_NON_SHARE |
		PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	},
	{
		/* DRAM region 2 */
		.virt = 0x7ffff000UL,
		.phys = 0x7ffff000UL,
		.size = 0x7e0d1000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE
	},
	{
		/* Framebuffer Reserved */
		.virt = 0xfe0d0000UL,
		.phys = 0xfe0d0000UL,
		.size = 0x01df0000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL_NC) | PTE_BLOCK_INNER_SHARE |PTE_BLOCK_PXN | PTE_BLOCK_UXN
	},
	{
		/* DRAM region 3 */
		.virt = 0xfecd0000UL,
		.phys = 0xfecd0000UL,
		.size = 0x4132f000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE
	},
	{
		/* DRAM Controller 0 Reserved */
		.virt = 0x03ffff000UL,
		.phys = 0x03ffff000UL,
		.size = 0x000001000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
		PTE_BLOCK_NON_SHARE |
		PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	},
	{
		/* DRAM region 4 */
		.virt = 0x140000000UL,
		.phys = 0x140000000UL,
		.size = 0x0c0000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) | PTE_BLOCK_OUTER_SHARE
	},
	{
		0,
	}
};

struct mm_region *mem_map = vicky_mem_map;
