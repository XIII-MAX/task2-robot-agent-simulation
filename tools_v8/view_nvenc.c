/* Optional RTX view encoder. Callers can force a fresh H.264 key frame
 * when they do not have the preceding frame. */
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>

typedef struct {
    AVCodecContext *codec;
    AVFrame *frame;
    AVPacket *packet;
    int64_t pts;
} ViewEncoder;

void atlas_nvenc_close(ViewEncoder *encoder) {
    if (!encoder)
        return;
    avcodec_free_context(&encoder->codec);
    av_frame_free(&encoder->frame);
    av_packet_free(&encoder->packet);
    av_free(encoder);
}

ViewEncoder *atlas_nvenc_open(int width, int height, int gpu, int aq) {
    const AVCodec *codec = avcodec_find_encoder_by_name("h264_nvenc");
    if (!codec)
        return NULL;
    ViewEncoder *encoder = av_mallocz(sizeof(*encoder));
    if (!encoder)
        return NULL;
    encoder->codec = avcodec_alloc_context3(codec);
    encoder->frame = av_frame_alloc();
    encoder->packet = av_packet_alloc();
    if (!encoder->codec || !encoder->frame || !encoder->packet)
        goto fail;
    AVCodecContext *context = encoder->codec;
    context->width = width;
    context->height = height;
    context->pix_fmt = AV_PIX_FMT_RGB0;
    context->time_base = (AVRational){1, 30};
    context->framerate = (AVRational){30, 1};
    context->gop_size = 30;
    context->max_b_frames = 0;
    context->color_range = AVCOL_RANGE_MPEG;
    context->colorspace = AVCOL_SPC_BT709;
    context->color_primaries = AVCOL_PRI_BT709;
    context->color_trc = AVCOL_TRC_BT709;
    if (av_opt_set(context->priv_data, "preset", "p3", 0) < 0 ||
        av_opt_set(context->priv_data, "tune", "ull", 0) < 0 ||
        av_opt_set(context->priv_data, "rc", "constqp", 0) < 0 ||
        av_opt_set_int(context->priv_data, "qp", aq, 0) < 0 ||
        av_opt_set_int(context->priv_data, "gpu", gpu, 0) < 0 ||
        av_opt_set_int(context->priv_data, "delay", 0, 0) < 0 ||
        av_opt_set_int(context->priv_data, "zerolatency", 1, 0) < 0 ||
        av_opt_set_int(context->priv_data, "forced-idr", 1, 0) < 0 ||
        avcodec_open2(context, codec, NULL) < 0)
        goto fail;
    encoder->frame->width = width;
    encoder->frame->height = height;
    encoder->frame->format = context->pix_fmt;
    if (av_frame_get_buffer(encoder->frame, 32) < 0)
        goto fail;
    return encoder;
fail:
    atlas_nvenc_close(encoder);
    return NULL;
}

int atlas_nvenc_frame_v2(ViewEncoder *encoder, const uint8_t *rgba, int stride,
                        int force_key, const uint8_t **output, int *is_key) {
    AVFrame *frame = encoder->frame;
    AVPacket *packet = encoder->packet;
    av_packet_unref(packet);
    int error = av_frame_make_writable(frame);
    if (error < 0)
        return error;
    av_image_copy_plane(frame->data[0], frame->linesize[0], rgba, stride,
                        frame->width * 4, frame->height);
    frame->pts = encoder->pts++;
    frame->pict_type = force_key ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    error = avcodec_send_frame(encoder->codec, frame);
    if (error < 0)
        return error;
    error = avcodec_receive_packet(encoder->codec, packet);
    if (error < 0)
        return error;
    *is_key = (packet->flags & AV_PKT_FLAG_KEY) != 0;
    if (force_key && !*is_key)
        return AVERROR_INVALIDDATA;
    *output = packet->data;
    return packet->size;
}
