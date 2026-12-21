// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, The Linux Foundation. All rights reserved.
 */

#include "drm/drm_bridge_connector.h"

#include "msm_kms.h"
#include "dsi.h"
#include <video/mipi_display.h>
#include <drm/drm_connector.h>
#include <drm/drm_property.h>

/*
 * Vendor SDE HDR capability blobs.
 *
 * The stock hardware/qcom display HAL (libsdedrm.so) populates
 * HWCDisplay::getHdrCapabilities() by reading two immutable blob properties
 * off the DSI connector: "hdr_properties" (drm_panel_hdr_properties, the
 * panel's HDR primaries + luminance headroom) and "ext_hdr_properties"
 * (drm_msm_ext_hdr_properties, the supported HDR types + nits). The mainline
 * DPU1 driver registers neither, so the HAL parses zero HDR capabilities and
 * SurfaceFlinger tears down the entire HDR + wide-gamut pipeline
 * (supportedHdrTypes=[], only NATIVE colour mode) even though every
 * framework/vendor property (ro.surface_flinger.has_HDR_display,
 * enable_hdr10_gpu_target, adaptive_hdr_supported) is set.
 *
 * These structures are copied verbatim from the vendor sde_drm uapi so the
 * binary layout the HAL reads matches field-for-field (note the __u8 followed
 * by __u32 in ext_hdr_properties: implicit padding is required to keep
 * hdr_supported at offset 4). Values are sourced from the panel DT node,
 * mirroring how the vendor dsi driver fills panel->hdr_props from
 * qcom,mdss-dsi-panel-hdr-*. Re-enables HDR capability reporting without
 * touching the atomic compose path; a panel node without
 * qcom,mdss-dsi-panel-hdr-enabled keeps the plain SDR behaviour.
 */
#define PIPA_DISPLAY_PRIMARIES_MAX	8

/* HDR EOTF, per vendor sde_drm uapi */
#define PIPA_HDR_EOTF_SMTPE_ST2084	0x2
#define PIPA_HDR_EOTF_HLG		0x3

struct pipa_panel_hdr_properties {
	u32 hdr_enabled;
	/* [WX, WY, RX, RY, GX, GY, BX, BY] */
	u32 display_primaries[PIPA_DISPLAY_PRIMARIES_MAX];
	u32 peak_brightness;
	u32 blackness_level;
};

struct pipa_ext_hdr_properties {
	u8 hdr_metadata_type_one;
	/* implicit 3-byte padding keeps hdr_supported at offset 4 */
	u32 hdr_supported;
	u32 hdr_eotf;
	u32 hdr_max_luminance;
	u32 hdr_avg_luminance;
	u32 hdr_min_luminance;
	u32 hdr_plus_supported;
};

/*
 * Synthesized CTA-861 EDID for the DSI connector.
 *
 * The live composer on this build is a vendor fork of AOSP drm_hwcomposer
 * (DHC), not the Qualcomm SDM composer: it maps only libdrm.so and links
 * libdisplay-info statically. Reverse-engineered from the shipped
 * composer-service binary, HwcDisplay::GetHdrCapabilities() and
 * ::GetColorModes() read the panel's colour capabilities out of the connector
 * "EDID" blob, parsed through LibdisplayEdidWrapper. Concretely:
 *   HDR10  <- cta colorimetry (bt2020_*) AND hdr_static eotf.pq
 *   HLG    <- cta colorimetry (bt2020_*) AND hdr_static eotf.hlg
 *   P3/BT2020 color modes <- cta colorimetry st2113_rgb / bt2020_rgb / ictcp
 * With no EDID the wrapper stays empty, so SF sees supportedHdrTypes=[] and
 * supportedColorModes=[NATIVE] no matter what the SDE blobs say. (The
 * hdr_properties/ext_hdr_properties blobs above are still consumed - by the
 * separate display-color HAL, which is what flips "wide color" - so both are
 * kept: blobs for the color HAL, EDID for the composer.)
 *
 * Note the EDID is necessary but not sufficient: the fork also gates both
 * queries behind its colour-pipeline mode (vendor.hwc.drm.enable_color_pipeline,
 * which needs a per-plane "COLOR_PIPELINE" enum, i.e. drm_colorop objects the
 * mainline DPU driver does not create yet) and, for HDR, behind a non-empty
 * connector "HDR_OUTPUT_METADATA" property.
 *
 * The blob below is a 2-block EDID (base + one CTA-861 extension) carrying
 * just the Colorimetry and HDR Static Metadata data blocks. It is written
 * straight onto the pre-existing edid_property (no drm_add_edid_modes(), so
 * the panel mode list is untouched) using values sourced from the same panel
 * DT node as the SDE blobs. libdisplay-info hard-rejects a bad magic,
 * version != 1, an invalid base checksum, or an EDID extension count that
 * disagrees with the blob size, so those are all filled exactly; checksums are
 * computed at runtime.
 */
struct pipa_hdr_edid {
	u8 base[128];
	u8 cta[128];
};

/*
 * EDID max-luminance byte encoding (CTA-861 / libdisplay-info):
 *   lum(byte i) = 50 * 2^(i/32)  cd/m^2, i in 0..255.
 * k_pow2_32[j] = round(2^(j/32) * 1000) for the fractional part.
 */
static const u32 k_pow2_32[32] = {
	1000, 1022, 1044, 1067, 1091, 1115, 1140, 1165,
	1191, 1217, 1244, 1272, 1300, 1329, 1359, 1390,
	1422, 1454, 1487, 1521, 1556, 1592, 1629, 1666,
	1705, 1745, 1786, 1828, 1871, 1915, 1960, 2006,
};

static u8 dsi_edid_encode_max_lum(u32 nits)
{
	u64 target = (u64)nits * 1000;	/* lum*1000 scale */
	int i;

	if (!nits)
		return 0;

	/* largest i with 50 * 2^(i/32) <= nits (0 below the 50-nit floor) */
	for (i = 1; i <= 255; i++) {
		u64 lum = 50ULL * (1u << (i >> 5)) * k_pow2_32[i & 31];

		if (lum > target)
			break;
	}

	return i - 1;
}

static u8 dsi_edid_block_checksum(const u8 *b)
{
	u8 sum = 0;
	int i;

	for (i = 0; i < 127; i++)
		sum += b[i];

	return (u8)(0u - sum);
}

static void dsi_edid_build(struct pipa_hdr_edid *e, u32 peak_nits, u32 avg_nits)
{
	static const u8 magic[8] = { 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00 };
	u8 *c = e->cta;
	int i;

	memset(e, 0, sizeof(*e));

	/* --- base block --- */
	memcpy(e->base, magic, sizeof(magic));
	e->base[18] = 1;	/* EDID version */
	e->base[19] = 4;	/* EDID revision */
	e->base[20] = 0x80;	/* digital input */
	for (i = 0x26; i <= 0x35; i++)
		e->base[i] = 0x01;	/* 0x0101 = "unused" standard timings */
	e->base[0x7E] = 1;	/* extension block count (read by parse_ext_count) */
	e->base[127] = dsi_edid_block_checksum(e->base);

	/* --- CTA-861 extension block --- */
	c[0] = 0x02;		/* CTA data block tag */
	c[1] = 0x03;		/* revision 3 */
	c[2] = 15;		/* DTD start offset (right after our data blocks) */
	c[3] = 0x00;		/* flags: no native DTDs, no basic audio */

	/* Colorimetry Data Block: tag 7 (extended), extended tag 5, length 3 */
	c[4] = (7u << 5) | 3u;	/* 0xE3 */
	c[5] = 0x05;		/* extended tag: Colorimetry */
	c[6] = 0xC0;		/* bit7 BT2020 RGB, bit6 BT2020 Y'cCbCr */
	c[7] = 0xC0;		/* bit7 ST2113 (DCI-P3), bit6 ICtCp */

	/* HDR Static Metadata Data Block: tag 7, extended tag 6, length 6 */
	c[8] = (7u << 5) | 6u;	/* 0xE6 */
	c[9] = 0x06;		/* extended tag: HDR Static Metadata */
	c[10] = 0x0C;		/* EOTFs: bit2 PQ (HDR10), bit3 HLG */
	c[11] = 0x01;		/* descriptors: bit0 Static Metadata Type 1 */
	c[12] = dsi_edid_encode_max_lum(peak_nits);
	c[13] = dsi_edid_encode_max_lum(avg_nits);
	c[14] = 0x00;		/* desired content min luminance: unset */

	c[127] = dsi_edid_block_checksum(c);
}

static int dsi_mgr_attach_edid_blob(struct drm_device *dev,
				    struct drm_connector *connector,
				    const void *data, size_t len)
{
	/*
	 * The connector's standard "EDID" property is already attached by
	 * drm_connector_init(). drm_object_attach_property() only ever appends
	 * (a duplicate that userspace's first-name-match lookup skips), so the
	 * value must be set in place. This core helper creates the blob,
	 * repoints connector->edid_blob_ptr (which also backs the sysfs 'edid'
	 * file) and updates the existing edid_property value via
	 * drm_object_property_set_value(). This is what the composer's
	 * DrmConnector::GetEdidBlob() reads by name.
	 */
	return drm_property_replace_global_blob(dev, &connector->edid_blob_ptr,
						len, data, &connector->base,
						dev->mode_config.edid_property);
}

/*
 * Colorspace enum values in the order the colorimetry extension defines
 * them (DRM_MODE_COLORIMETRY_* == index). This mirrors the private
 * colorspace_names[] table in drm_connector.c; the hdmi/dp helpers that use
 * it are not exported and filter out exactly the entries a DSI panel needs.
 */
static const struct drm_prop_enum_list dsi_colorspace_names[] = {
	{ DRM_MODE_COLORIMETRY_DEFAULT,		"Default" },
	{ DRM_MODE_COLORIMETRY_SMPTE_170M_YCC,	"SMPTE_170M_YCC" },
	{ DRM_MODE_COLORIMETRY_BT709_YCC,	"BT709_YCC" },
	{ DRM_MODE_COLORIMETRY_XVYCC_601,	"XVYCC_601" },
	{ DRM_MODE_COLORIMETRY_XVYCC_709,	"XVYCC_709" },
	{ DRM_MODE_COLORIMETRY_SYCC_601,	"SYCC_601" },
	{ DRM_MODE_COLORIMETRY_OPYCC_601,	"opYCC_601" },
	{ DRM_MODE_COLORIMETRY_OPRGB,		"opRGB" },
	{ DRM_MODE_COLORIMETRY_BT2020_CYCC,	"BT2020_CYCC" },
	{ DRM_MODE_COLORIMETRY_BT2020_RGB,	"BT2020_RGB" },
	{ DRM_MODE_COLORIMETRY_BT2020_YCC,	"BT2020_YCC" },
	{ DRM_MODE_COLORIMETRY_DCI_P3_RGB_D65,	"DCI-P3_RGB_D65" },
	{ DRM_MODE_COLORIMETRY_DCI_P3_RGB_THEATER, "DCI-P3_RGB_Theater" },
	{ DRM_MODE_COLORIMETRY_RGB_WIDE_FIXED,	"RGB_WIDE_FIXED" },
	{ DRM_MODE_COLORIMETRY_RGB_WIDE_FLOAT,	"RGB_WIDE_FLOAT" },
	{ DRM_MODE_COLORIMETRY_BT601_YCC,	"BT601_YCC" },
};

static int dsi_mgr_install_colorspace(struct drm_device *dev,
				      struct drm_connector *connector)
{
	struct drm_property *prop;

	if (connector->colorspace_property)
		return 0;

	prop = drm_property_create_enum(dev, 0, "Colorspace",
					dsi_colorspace_names,
					ARRAY_SIZE(dsi_colorspace_names));
	if (!prop)
		return -ENOMEM;

	/*
	 * Deliberately not going through drm_connector_attach_colorspace_property():
	 * that variant also forces the value to DRM_MODE_COLORIMETRY_NO_DATA,
	 * which some userspace treats as "unset". Default enum value 0 is
	 * "Default", the value SF expects before it picks a mode.
	 */
	drm_object_attach_property(&connector->base, prop, 0);
	connector->colorspace_property = prop;

	return 0;
}

static int dsi_mgr_attach_hdr_blob(struct drm_device *dev,
				   struct drm_connector *connector,
				   const char *name, const void *data,
				   size_t len)
{
	struct drm_property_blob *blob;
	struct drm_property *prop;

	blob = drm_property_create_blob(dev, len, data);
	if (IS_ERR(blob))
		return PTR_ERR(blob);

	prop = drm_property_create(dev, DRM_MODE_PROP_BLOB | DRM_MODE_PROP_IMMUTABLE,
				   name, 0);
	if (!prop) {
		/* blob is released at drm_mode_config_cleanup() via blob_list */
		return -ENOMEM;
	}

	drm_object_attach_property(&connector->base, prop, blob->base.id);
	return 0;
}

static void dsi_mgr_install_hdr_caps(struct msm_dsi *msm_dsi,
				     struct drm_connector *connector)
{
	struct drm_device *dev = msm_dsi->dev;
	struct device_node *dsi_of = msm_dsi->pdev->dev.of_node;
	struct device_node *of;
	struct pipa_panel_hdr_properties panel_hdr = { };
	struct pipa_ext_hdr_properties ext = { };
	u32 eotf = PIPA_HDR_EOTF_SMTPE_ST2084;
	int ret;

	if (!connector || !dsi_of)
		return;

	/* HDR metadata lives on the panel child node, fall back to host */
	of = of_get_child_by_name(dsi_of, "panel");
	if (!of)
		of = dsi_of;

	if (!of_property_read_bool(of, "qcom,mdss-dsi-panel-hdr-enabled"))
		goto out;

	ret = of_property_read_u32_array(of, "qcom,mdss-dsi-panel-hdr-color-primaries",
					 panel_hdr.display_primaries,
					 PIPA_DISPLAY_PRIMARIES_MAX);
	if (ret)
		drm_dbg_kms(dev, "dsi-hdr: no/short hdr-color-primaries (%d)\n", ret);

	of_property_read_u32(of, "qcom,mdss-dsi-panel-peak-brightness",
			     &panel_hdr.peak_brightness);
	of_property_read_u32(of, "qcom,mdss-dsi-panel-blackness-level",
			     &panel_hdr.blackness_level);
	of_property_read_u32(of, "qcom,mdss-dsi-panel-hdr-eotf", &eotf);
	panel_hdr.hdr_enabled = 1;

	ext.hdr_metadata_type_one = 1;
	ext.hdr_supported = 1;
	ext.hdr_eotf = eotf;
	ext.hdr_max_luminance = panel_hdr.peak_brightness;
	ext.hdr_avg_luminance = panel_hdr.peak_brightness;
	of_property_read_u32(of, "qcom,mdss-dsi-panel-hdr-avg-luminance",
			     &ext.hdr_avg_luminance);
	ext.hdr_min_luminance = panel_hdr.blackness_level;
	ext.hdr_plus_supported =
		of_property_read_bool(of, "qcom,mdss-dsi-panel-hdr10plus-enabled");

	ret = dsi_mgr_attach_hdr_blob(dev, connector, "hdr_properties",
				      &panel_hdr, sizeof(panel_hdr));
	if (ret)
		goto out;

	ret = dsi_mgr_attach_hdr_blob(dev, connector, "ext_hdr_properties",
				      &ext, sizeof(ext));
	if (ret)
		goto out;

	/*
	 * The composer (drm_hwcomposer) derives HDR10/HLG + wide-gamut colour
	 * modes purely from a CTA-861 EDID on the connector, so also publish a
	 * synthesized 2-block EDID on the core "EDID" property. Values are the
	 * same DT source, converted from the vendor 0.0001-nit units to cd/m2.
	 */
	{
		struct pipa_hdr_edid edid;
		u32 peak_nits = panel_hdr.peak_brightness / 10000;
		u32 avg_nits = ext.hdr_avg_luminance / 10000;

		dsi_edid_build(&edid, peak_nits, avg_nits);
		ret = dsi_mgr_attach_edid_blob(dev, connector, &edid,
					       sizeof(edid));
		if (ret)
			goto out;
	}

	/*
	 * The vendor composer fork additionally builds its colour-mode and
	 * HDR-support tables by name-probing the standard "Colorspace" enum
	 * connector property (Default / BT2020_* / DCI-P3_RGB_D65 /
	 * RGB_WIDE_FIXED / ...). No DSI connector gets that property in
	 * mainline, so the fork's colour pipeline stays disabled no matter
	 * what the EDID says - it never reaches its libdisplay-info wrapper.
	 * Synthesize the full colorimetry enum list here; atomic writes to it
	 * are already handled generically by the core
	 * (drm_atomic_connector_set_property -> state->colorspace).
	 */
	ret = dsi_mgr_install_colorspace(dev, connector);
	if (ret)
		goto out;

	/*
	 * Same fork also refuses to report any HDR type unless the connector
	 * carries the standard "HDR_OUTPUT_METADATA" blob property - that is
	 * how userspace pushes CTA-861 HDR static metadata down to the
	 * display. The property itself is created unconditionally with the
	 * mode config; nothing attaches it for a DSI connector in mainline.
	 * Core handles the atomic set (drm_atomic_connector_set_property
	 * matches on config->hdr_output_metadata_property), so the value just
	 * rides along in the connector state.
	 */
	drm_connector_attach_hdr_output_metadata_property(connector);

	drm_info(dev, "dsi-hdr: advertising HDR (eotf=%u max=%u avg=%u min=%u plus=%u)\n",
		 ext.hdr_eotf, ext.hdr_max_luminance, ext.hdr_avg_luminance,
		 ext.hdr_min_luminance, ext.hdr_plus_supported);

out:
	if (of != dsi_of)
		of_node_put(of);
}

#define DSI_CLOCK_MASTER	DSI_0
#define DSI_CLOCK_SLAVE		DSI_1

#define DSI_LEFT		DSI_0
#define DSI_RIGHT		DSI_1

/* According to the current drm framework sequence, take the encoder of
 * DSI_1 as master encoder
 */
#define DSI_ENCODER_MASTER	DSI_1
#define DSI_ENCODER_SLAVE	DSI_0

struct msm_dsi_manager {
	struct msm_dsi *dsi[DSI_MAX];

	bool is_bonded_dsi;
	bool is_sync_needed;
	int master_dsi_link_id;
};

static struct msm_dsi_manager msm_dsim_glb;

#define IS_BONDED_DSI()		(msm_dsim_glb.is_bonded_dsi)
#define IS_SYNC_NEEDED()	(msm_dsim_glb.is_sync_needed)
#define IS_MASTER_DSI_LINK(id)	(msm_dsim_glb.master_dsi_link_id == id)

static inline struct msm_dsi *dsi_mgr_get_dsi(int id)
{
	return msm_dsim_glb.dsi[id];
}

static inline struct msm_dsi *dsi_mgr_get_other_dsi(int id)
{
	return msm_dsim_glb.dsi[(id + 1) % DSI_MAX];
}

static int dsi_mgr_parse_of(struct device_node *np, int id)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	/* We assume 2 dsi nodes have the same information of bonded dsi and
	 * sync-mode, and only one node specifies master in case of bonded mode.
	 */
	if (!msm_dsim->is_bonded_dsi)
		msm_dsim->is_bonded_dsi = of_property_read_bool(np, "qcom,dual-dsi-mode");

	if (msm_dsim->is_bonded_dsi) {
		if (of_property_read_bool(np, "qcom,master-dsi"))
			msm_dsim->master_dsi_link_id = id;
		if (!msm_dsim->is_sync_needed)
			msm_dsim->is_sync_needed = of_property_read_bool(
					np, "qcom,sync-dual-dsi");
	}

	return 0;
}

static int dsi_mgr_setup_components(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct msm_dsi *clk_master_dsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *clk_slave_dsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	if (!IS_BONDED_DSI()) {
		/*
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(msm_dsi->phy, MSM_DSI_PHY_STANDALONE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);

		ret = msm_dsi_host_register(msm_dsi->host);
		if (ret)
			return ret;
	} else if (other_dsi) {
		struct msm_dsi *master_link_dsi = IS_MASTER_DSI_LINK(id) ?
							msm_dsi : other_dsi;
		struct msm_dsi *slave_link_dsi = IS_MASTER_DSI_LINK(id) ?
							other_dsi : msm_dsi;

		/*
		 * PLL0 is to drive both DSI link clocks in bonded DSI mode.
		 *
		 * Set the usecase before calling msm_dsi_host_register(), which would
		 * already program the PLL source mux based on a default usecase.
		 */
		msm_dsi_phy_set_usecase(clk_master_dsi->phy,
					MSM_DSI_PHY_MASTER);
		msm_dsi_phy_set_usecase(clk_slave_dsi->phy,
					MSM_DSI_PHY_SLAVE);
		msm_dsi_host_set_phy_mode(msm_dsi->host, msm_dsi->phy);
		msm_dsi_host_set_phy_mode(other_dsi->host, other_dsi->phy);

		/* Register slave host first, so that slave DSI device
		 * has a chance to probe, and do not block the master
		 * DSI device's probe.
		 * Also, do not check defer for the slave host,
		 * because only master DSI device adds the panel to global
		 * panel list. The panel's device is the master DSI device.
		 */
		ret = msm_dsi_host_register(slave_link_dsi->host);
		if (ret)
			return ret;
		ret = msm_dsi_host_register(master_link_dsi->host);
		if (ret)
			return ret;
	}

	return 0;
}

static int enable_phy(struct msm_dsi *msm_dsi,
		      struct msm_dsi_phy_shared_timings *shared_timings)
{
	struct msm_dsi_phy_clk_request clk_req;
	bool is_bonded_dsi = IS_BONDED_DSI();

	msm_dsi_host_get_phy_clk_req(msm_dsi->host, &clk_req, is_bonded_dsi);

	return msm_dsi_phy_enable(msm_dsi->phy, &clk_req, shared_timings);
}

static int
dsi_mgr_phy_enable(int id,
		   struct msm_dsi_phy_shared_timings shared_timings[DSI_MAX])
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	int ret;

	/* In case of bonded DSI, some registers in PHY1 have been programmed
	 * during PLL0 clock's set_rate. The PHY1 reset called by host1 here
	 * will silently reset those PHY1 registers. Therefore we need to reset
	 * and enable both PHYs before any PLL clock operation.
	 */
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			msm_dsi_host_reset_phy(mdsi->host);
			msm_dsi_host_reset_phy(sdsi->host);

			ret = enable_phy(mdsi,
					 &shared_timings[DSI_CLOCK_MASTER]);
			if (ret)
				return ret;
			ret = enable_phy(sdsi,
					 &shared_timings[DSI_CLOCK_SLAVE]);
			if (ret) {
				msm_dsi_phy_disable(mdsi->phy);
				return ret;
			}
		}
	} else {
		msm_dsi_host_reset_phy(msm_dsi->host);
		ret = enable_phy(msm_dsi, &shared_timings[id]);
		if (ret)
			return ret;
	}

	msm_dsi->phy_enabled = true;

	return 0;
}

static void dsi_mgr_phy_disable(int id)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *mdsi = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *sdsi = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	/* disable DSI phy
	 * In bonded dsi configuration, the phy should be disabled for the
	 * first controller only when the second controller is disabled.
	 */
	msm_dsi->phy_enabled = false;
	if (IS_BONDED_DSI() && mdsi && sdsi) {
		if (!mdsi->phy_enabled && !sdsi->phy_enabled) {
			msm_dsi_phy_disable(sdsi->phy);
			msm_dsi_phy_disable(mdsi->phy);
		}
	} else {
		msm_dsi_phy_disable(msm_dsi->phy);
	}
}

struct dsi_bridge {
	struct drm_bridge base;
	int id;
};

#define to_dsi_bridge(x) container_of(x, struct dsi_bridge, base)

static int dsi_mgr_bridge_get_id(struct drm_bridge *bridge)
{
	struct dsi_bridge *dsi_bridge = to_dsi_bridge(bridge);
	return dsi_bridge->id;
}

static atomic_t pipa_pending_scan_rate = ATOMIC_INIT(0);

static int dsi_mgr_pipa_send_cmds(const u8 (*commands)[2], unsigned int count)
{
	struct msm_dsi *master = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *peer = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	if (!master || !master->host || !peer || !peer->host ||
	    !IS_BONDED_DSI() || !IS_SYNC_NEEDED())
		return -ENODEV;
	return msm_dsi_host_pipa_scan_batch(master->host, peer->host,
					    commands, count, true);
}

int msm_dsi_manager_pipa_pen_clear(void)
{
	static const u8 clear_cmds[3][2] = {
		{0xff, 0x10}, {0xfb, 0x01}, {0xb2, 0x80},
	};

	return dsi_mgr_pipa_send_cmds(clear_cmds, ARRAY_SIZE(clear_cmds));
}

static int dsi_mgr_pipa_scan_sync(unsigned int rate)
{
	u8 commands[4][2] = { {0xff, 0x10}, {0xfb, 0x01},
		{0xb3, 0x40}, {0xb2, 0x91} };

	if (rate == 90) {
		commands[2][1] = 0x80;
		commands[3][1] = 0;
	} else if (rate == 144) {
		commands[2][1] = 0;
		commands[3][1] = 0;
	}
	return dsi_mgr_pipa_send_cmds(commands, ARRAY_SIZE(commands));
}

void msm_dsi_manager_post_refresh_kickoff(void)
{
	unsigned int rate = atomic_xchg(&pipa_pending_scan_rate, 0);

	if (rate && dsi_mgr_pipa_scan_sync(rate))
		atomic_cmpxchg(&pipa_pending_scan_rate, 0, rate);
}

void msm_dsi_manager_finish_refresh(void)
{
	struct msm_dsi *master = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *slave = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);
	unsigned int rate;

	if (!IS_BONDED_DSI() || !master || !slave)
		return;
	msm_dsi_host_finish_refresh(master->host, slave->host);
	rate = atomic_xchg(&pipa_pending_scan_rate, 0);
	if (rate)
		dsi_mgr_pipa_scan_sync(rate);
}

int msm_dsi_manager_refresh_lock(void)
{
	struct msm_dsi *master = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *slave = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	if (!IS_BONDED_DSI() || !master || !slave)
		return -EINVAL;
	return msm_dsi_host_refresh_timing_pair_lock(master->host, slave->host);
}

void msm_dsi_manager_refresh_arm_locked(const struct drm_display_mode *mode)
{
	struct msm_dsi *master = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *slave = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	msm_dsi_host_refresh_timing_pair_arm_locked(master->host, slave->host,
						    mode);
	atomic_set(&pipa_pending_scan_rate, drm_mode_vrefresh(mode));
}

void msm_dsi_manager_refresh_unlock(void)
{
	struct msm_dsi *master = dsi_mgr_get_dsi(DSI_CLOCK_MASTER);
	struct msm_dsi *slave = dsi_mgr_get_dsi(DSI_CLOCK_SLAVE);

	if (!IS_BONDED_DSI() || !master || !slave)
		return;
	msm_dsi_host_refresh_timing_pair_unlock(master->host, slave->host);
}

static int dsi_mgr_bridge_power_on(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct msm_dsi_phy_shared_timings phy_shared_timings[DSI_MAX];
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	ret = dsi_mgr_phy_enable(id, phy_shared_timings);
	if (ret)
		goto phy_en_fail;

	ret = msm_dsi_host_power_on(host, &phy_shared_timings[id], is_bonded_dsi, msm_dsi->phy);
	if (ret) {
		pr_err("%s: power on host %d failed, %d\n", __func__, id, ret);
		goto host_on_fail;
	}

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_power_on(msm_dsi1->host,
				&phy_shared_timings[DSI_1], is_bonded_dsi, msm_dsi1->phy);
		if (ret) {
			pr_err("%s: power on host1 failed, %d\n",
							__func__, ret);
			goto host1_on_fail;
		}
	}

	/*
	 * Enable before preparing the panel, disable after unpreparing, so
	 * that the panel can communicate over the DSI link.
	 */
	msm_dsi_host_enable_irq(host);
	if (is_bonded_dsi && msm_dsi1)
		msm_dsi_host_enable_irq(msm_dsi1->host);

	return 0;

host1_on_fail:
	msm_dsi_host_power_off(host);
host_on_fail:
	dsi_mgr_phy_disable(id);
phy_en_fail:
	return ret;
}

static void dsi_mgr_bridge_power_off(struct drm_bridge *bridge)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();

	msm_dsi_host_disable_irq(host);
	if (is_bonded_dsi && msm_dsi1) {
		msm_dsi_host_disable_irq(msm_dsi1->host);
		msm_dsi_host_power_off(msm_dsi1->host);
	}
	msm_dsi_host_power_off(host);
	dsi_mgr_phy_disable(id);
}

static void dsi_mgr_bridge_pre_enable(struct drm_bridge *bridge,
				      struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	/* Do nothing with the host if it is slave-DSI in case of bonded DSI */
	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	ret = dsi_mgr_bridge_power_on(bridge);
	if (ret) {
		dev_err(&msm_dsi->pdev->dev, "Power on failed: %d\n", ret);
		return;
	}

	ret = msm_dsi_host_enable(host);
	if (ret) {
		pr_err("%s: enable host %d failed, %d\n", __func__, id, ret);
		goto host_en_fail;
	}

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_enable(msm_dsi1->host);
		if (ret) {
			pr_err("%s: enable host1 failed, %d\n", __func__, ret);
			goto host1_en_fail;
		}
	}

	return;

host1_en_fail:
	msm_dsi_host_disable(host);
host_en_fail:
	dsi_mgr_bridge_power_off(bridge);
}

void msm_dsi_manager_tpg_enable(void)
{
	struct msm_dsi *m_dsi = dsi_mgr_get_dsi(DSI_0);
	struct msm_dsi *s_dsi = dsi_mgr_get_dsi(DSI_1);

	/* if dual dsi, trigger tpg on master first then slave */
	if (m_dsi) {
		msm_dsi_host_test_pattern_en(m_dsi->host);
		if (IS_BONDED_DSI() && s_dsi)
			msm_dsi_host_test_pattern_en(s_dsi->host);
	}
}

static void dsi_mgr_bridge_post_disable(struct drm_bridge *bridge,
					struct drm_atomic_commit *commit)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *msm_dsi1 = dsi_mgr_get_dsi(DSI_1);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();
	int ret;

	DBG("id=%d", id);

	/*
	 * Do nothing with the host if it is slave-DSI in case of bonded DSI.
	 * It is safe to call dsi_mgr_phy_disable() here because a single PHY
	 * won't be diabled until both PHYs request disable.
	 */
	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		goto disable_phy;

	ret = msm_dsi_host_disable(host);
	if (ret)
		pr_err("%s: host %d disable failed, %d\n", __func__, id, ret);

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_disable(msm_dsi1->host);
		if (ret)
			pr_err("%s: host1 disable failed, %d\n", __func__, ret);
	}

	msm_dsi_host_disable_irq(host);
	if (is_bonded_dsi && msm_dsi1)
		msm_dsi_host_disable_irq(msm_dsi1->host);

	/* Save PHY status if it is a clock source */
	msm_dsi_phy_pll_save_state(msm_dsi->phy);

	ret = msm_dsi_host_power_off(host);
	if (ret)
		pr_err("%s: host %d power off failed,%d\n", __func__, id, ret);

	if (is_bonded_dsi && msm_dsi1) {
		ret = msm_dsi_host_power_off(msm_dsi1->host);
		if (ret)
			pr_err("%s: host1 power off failed, %d\n",
								__func__, ret);
	}

disable_phy:
	dsi_mgr_phy_disable(id);
}

static void dsi_mgr_bridge_mode_set(struct drm_bridge *bridge,
		const struct drm_display_mode *mode,
		const struct drm_display_mode *adjusted_mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_bonded_dsi = IS_BONDED_DSI();

	DBG("set mode: " DRM_MODE_FMT, DRM_MODE_ARG(mode));

	if (is_bonded_dsi && !IS_MASTER_DSI_LINK(id))
		return;

	msm_dsi_host_set_display_mode(host, adjusted_mode);
	if (is_bonded_dsi && other_dsi)
		msm_dsi_host_set_display_mode(other_dsi->host, adjusted_mode);
}

static enum drm_mode_status dsi_mgr_bridge_mode_valid(struct drm_bridge *bridge,
						      const struct drm_display_info *info,
						      const struct drm_display_mode *mode)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	struct platform_device *pdev = msm_dsi->pdev;
	struct dev_pm_opp *opp;
	unsigned long byte_clk_rate;

	byte_clk_rate = dsi_byte_clk_get_rate(host, IS_BONDED_DSI(), mode);

	opp = dev_pm_opp_find_freq_ceil(&pdev->dev, &byte_clk_rate);
	if (!IS_ERR(opp)) {
		dev_pm_opp_put(opp);
	} else if (PTR_ERR(opp) == -ERANGE) {
		/*
		 * An empty table is created by devm_pm_opp_set_clkname() even
		 * if there is none. Thus find_freq_ceil will still return
		 * -ERANGE in such case.
		 */
		if (dev_pm_opp_get_opp_count(&pdev->dev) != 0)
			return MODE_CLOCK_RANGE;
	} else {
			return MODE_ERROR;
	}

	return msm_dsi_host_check_dsc(host, mode);
}

static int dsi_mgr_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	int id = dsi_mgr_bridge_get_id(bridge);
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);

	return drm_bridge_attach(encoder, msm_dsi->next_bridge,
				 bridge, flags);
}

static const struct drm_bridge_funcs dsi_mgr_bridge_funcs = {
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.attach = dsi_mgr_bridge_attach,
	.atomic_pre_enable = dsi_mgr_bridge_pre_enable,
	.atomic_post_disable = dsi_mgr_bridge_post_disable,
	.mode_set = dsi_mgr_bridge_mode_set,
	.mode_valid = dsi_mgr_bridge_mode_valid,
};

/* initialize bridge */
int msm_dsi_manager_connector_init(struct msm_dsi *msm_dsi,
				   struct drm_encoder *encoder)
{
	struct drm_device *dev = msm_dsi->dev;
	struct drm_bridge *bridge;
	struct dsi_bridge *dsi_bridge;
	struct drm_connector *connector;
	int ret;

	dsi_bridge = devm_drm_bridge_alloc(msm_dsi->dev->dev, struct dsi_bridge, base,
					   &dsi_mgr_bridge_funcs);
	if (IS_ERR(dsi_bridge))
		return PTR_ERR(dsi_bridge);

	dsi_bridge->id = msm_dsi->id;

	bridge = &dsi_bridge->base;

	ret = devm_drm_bridge_add(msm_dsi->dev->dev, bridge);
	if (ret)
		return ret;

	ret = drm_bridge_attach(encoder, bridge, NULL, DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(dev, encoder);
	if (IS_ERR(connector)) {
		DRM_ERROR("Unable to create bridge connector\n");
		return PTR_ERR(connector);
	}

	dsi_mgr_install_hdr_caps(msm_dsi, connector);

	return 0;
}

int msm_dsi_manager_cmd_xfer(int id, const struct mipi_dsi_msg *msg)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;
	bool is_read = (msg->rx_buf && msg->rx_len);
	bool need_sync = (IS_SYNC_NEEDED() && !is_read);
	int ret;

	if (!msg->tx_buf || !msg->tx_len)
		return 0;

	/*
	 * In bonded sync mode, both links receive the same command triggered
	 * from the master DSI link. Skip the non-master link call and commit
	 * both hosts together when the master link transfers the command.
	 */
	if (need_sync && !IS_MASTER_DSI_LINK(id))
		return is_read ? msg->rx_len : msg->tx_len;

	if (need_sync && !other_dsi)
		return -ENODEV;

	if (need_sync && other_dsi) {
		ret = msm_dsi_host_xfer_prepare(other_dsi->host, msg);
		if (ret) {
			pr_err("%s: failed to prepare non-trigger host, %d\n",
				__func__, ret);
			return ret;
		}
	}
	ret = msm_dsi_host_xfer_prepare(host, msg);
	if (ret) {
		pr_err("%s: failed to prepare host, %d\n", __func__, ret);
		goto restore_other;
	}

	ret = is_read ? msm_dsi_host_cmd_rx(host, msg) :
			msm_dsi_host_cmd_tx(host, msg);

	msm_dsi_host_xfer_restore(host, msg);

restore_other:
	if (need_sync && other_dsi)
		msm_dsi_host_xfer_restore(other_dsi->host, msg);

	return ret;
}

bool msm_dsi_manager_cmd_xfer_trigger(int id, u32 dma_base, u32 len)
{
	struct msm_dsi *msm_dsi = dsi_mgr_get_dsi(id);
	struct msm_dsi *other_dsi = dsi_mgr_get_other_dsi(id);
	struct mipi_dsi_host *host = msm_dsi->host;

	if (IS_SYNC_NEEDED() && !IS_MASTER_DSI_LINK(id))
		return false;

	if (IS_SYNC_NEEDED() && other_dsi)
		msm_dsi_host_cmd_xfer_commit(other_dsi->host, dma_base, len);

	msm_dsi_host_cmd_xfer_commit(host, dma_base, len);

	return true;
}

int msm_dsi_manager_register(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;
	int id = msm_dsi->id;
	int ret;

	if (id >= DSI_MAX) {
		pr_err("%s: invalid id %d\n", __func__, id);
		return -EINVAL;
	}

	if (msm_dsim->dsi[id]) {
		pr_err("%s: dsi%d already registered\n", __func__, id);
		return -EBUSY;
	}

	msm_dsim->dsi[id] = msm_dsi;

	ret = dsi_mgr_parse_of(msm_dsi->pdev->dev.of_node, id);
	if (ret) {
		pr_err("%s: failed to parse OF DSI info\n", __func__);
		goto fail;
	}

	ret = dsi_mgr_setup_components(id);
	if (ret) {
		pr_err("%s: failed to register mipi dsi host for DSI %d: %d\n",
			__func__, id, ret);
		goto fail;
	}

	return 0;

fail:
	msm_dsim->dsi[id] = NULL;
	return ret;
}

void msm_dsi_manager_unregister(struct msm_dsi *msm_dsi)
{
	struct msm_dsi_manager *msm_dsim = &msm_dsim_glb;

	if (msm_dsi->host)
		msm_dsi_host_unregister(msm_dsi->host);

	if (msm_dsi->id >= 0)
		msm_dsim->dsi[msm_dsi->id] = NULL;
}

bool msm_dsi_is_bonded_dsi(struct msm_dsi *msm_dsi)
{
	return IS_BONDED_DSI();
}

bool msm_dsi_is_master_dsi(struct msm_dsi *msm_dsi)
{
	return IS_MASTER_DSI_LINK(msm_dsi->id);
}

const char *msm_dsi_get_te_source(struct msm_dsi *msm_dsi)
{
	return msm_dsi->te_source;
}
