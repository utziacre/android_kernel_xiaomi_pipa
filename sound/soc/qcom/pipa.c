// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi Pad 6 (pipa): QDSP6 tertiary TDM playback to four AW88261 amplifiers,
 * LPASS VA macro DMIC capture, and WCD9380 SoundWire microphone capture.
 */

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "common.h"
#include "qdsp6/q6afe.h"
#include "sdw.h"

struct pipa_data {
	struct sdw_stream_runtime *capture;
	bool prepared;
};

static int pipa_fixup(struct snd_soc_pcm_runtime *rtd,
		      struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *format = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = rate->max = 48000;
	if (snd_soc_rtd_to_cpu(rtd, 0)->id == VA_CODEC_DMA_TX_0 ||
	    snd_soc_rtd_to_cpu(rtd, 0)->id == TX_CODEC_DMA_TX_3) {
		unsigned int count = channels->min;

		if (snd_soc_rtd_to_cpu(rtd, 0)->id == VA_CODEC_DMA_TX_0)
			count = 1;
		else if (count < 1 || count > 4 || count != channels->max)
			return -EINVAL;
		channels->min = channels->max = count;
		snd_mask_none(format);
		snd_mask_set_format(format, SNDRV_PCM_FORMAT_S16_LE);
		return 0;
	}

	channels->min = channels->max = 2;
	snd_mask_none(format);
	snd_mask_set_format(format, SNDRV_PCM_FORMAT_S24_LE);
	return 0;
}

static int pipa_hw_params(struct snd_pcm_substream *substream,
			  struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	const unsigned int offsets[] = { 0, 4 };
	/*
	 * Landscape stereo mapping across the four AW88261 amplifiers:
	 *   SPK0 (3-0034, tl) & SPK3 (3-0035, tr) -> TDM slot 0 (Left)
	 *   SPK1 (1-0036, bl) & SPK2 (1-0037, br) -> TDM slot 1 (Right)
	 * Keep distinct TX feedback slots (0..3) so the amps never collide.
	 */
	static const unsigned int rx_masks[4] = {
		BIT(0), BIT(1), BIT(1), BIT(0)
	};
	int i, ret;

	/* Four 32-bit TDM slots on the wire, two active channels at offsets 0 and 4. */
	ret = snd_soc_dai_set_tdm_slot(cpu, 0, 0x3, 4, 32);
	if (ret)
		return ret;
	ret = snd_soc_dai_set_channel_map(cpu, 0, NULL, 2, offsets);
	if (ret)
		return ret;
	for (i = 0; i < rtd->dai_link->num_codecs && i < ARRAY_SIZE(rx_masks); i++) {
		ret = snd_soc_dai_set_tdm_slot(snd_soc_rtd_to_codec(rtd, i),
					       BIT(i), rx_masks[i], 4, 32);
		if (ret)
			return ret;
	}
	return snd_soc_dai_set_sysclk(cpu, Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT,
				      48000 * 4 * 32, SNDRV_PCM_STREAM_PLAYBACK);
}

static void pipa_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	snd_soc_dai_set_sysclk(snd_soc_rtd_to_cpu(rtd, 0),
			       Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT, 0,
			       SNDRV_PCM_STREAM_PLAYBACK);
}

static const struct snd_soc_ops pipa_ops = {
	.hw_params = pipa_hw_params,
	.shutdown = pipa_shutdown,
};

static int pipa_capture_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int tx_num = 0, tx_mask = 0, rx_num = 0, rx_mask = 0;
	int ret;

	ret = snd_soc_dai_get_channel_map(snd_soc_rtd_to_codec(rtd, 0),
					  &tx_num, &tx_mask, &rx_num, &rx_mask);
	if (ret)
		return ret;
	if (tx_num != params_channels(params) || !tx_mask)
		return -EINVAL;
	return snd_soc_dai_set_channel_map(snd_soc_rtd_to_cpu(rtd, 0),
					   tx_num, &tx_mask, 0, NULL);
}

static const struct snd_soc_ops pipa_capture_ops = {
	.hw_params = pipa_capture_params,
};

static int pipa_wcd_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *macro = snd_soc_rtd_to_codec(rtd, 2);
	unsigned int tx_num = 0, tx_mask = 0, rx_num = 0, rx_mask = 0;
	int ret;

	ret = snd_soc_dai_get_channel_map(macro, &tx_num, &tx_mask,
					  &rx_num, &rx_mask);
	if (ret)
		return ret;
	if (tx_num != params_channels(params) || !tx_mask)
		return -EINVAL;
	return snd_soc_dai_set_channel_map(snd_soc_rtd_to_cpu(rtd, 0),
					   tx_num, &tx_mask, 0, NULL);
}

static int pipa_wcd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct pipa_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->prepared);
}

static int pipa_wcd_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct pipa_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_hw_free(substream, &data->prepared);
}

static const struct snd_soc_ops pipa_wcd_ops = {
	.startup = qcom_snd_sdw_startup,
	.hw_params = pipa_wcd_params,
	.prepare = pipa_wcd_prepare,
	.hw_free = pipa_wcd_free,
	.shutdown = qcom_snd_sdw_shutdown,
};

static int pipa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	struct pipa_data *data;
	int ret, i, j;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->driver_name = "pipa";

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	snd_soc_card_set_drvdata(card, data);

	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	for_each_card_prelinks(card, i, link) {
		if (!link->no_pcm)
			continue;
		link->be_hw_params_fixup = pipa_fixup;
		if (!strcmp(link->name, "WCD Microphone Capture")) {
			link->ops = &pipa_wcd_ops;
			continue;
		}
		if (link->num_codecs == 1 &&
		    !strcmp(link->name, "Digital Microphone Capture")) {
			link->ops = &pipa_capture_ops;
			continue;
		}
		link->ops = &pipa_ops;
		card->num_configs = link->num_codecs;
		card->codec_conf = devm_kcalloc(dev, card->num_configs,
						sizeof(*card->codec_conf),
						GFP_KERNEL);
		if (!card->codec_conf)
			return -ENOMEM;
		for (j = 0; j < link->num_codecs; j++) {
			card->codec_conf[j].dlc.of_node = link->codecs[j].of_node;
			card->codec_conf[j].name_prefix = devm_kasprintf(dev, GFP_KERNEL,
									 "SPK%d", j);
			if (!card->codec_conf[j].name_prefix)
				return -ENOMEM;
		}
	}

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id pipa_match[] = {
	{ .compatible = "xiaomi,pipa-sndcard" },
	{ }
};
MODULE_DEVICE_TABLE(of, pipa_match);

static struct platform_driver pipa_driver = {
	.probe = pipa_probe,
	.driver = {
		.name = "pipa-audio",
		.of_match_table = pipa_match,
	},
};
module_platform_driver(pipa_driver);

MODULE_DESCRIPTION("Xiaomi Pad 6 QDSP6 audio machine driver");
MODULE_LICENSE("GPL");
