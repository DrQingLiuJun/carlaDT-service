#include <arpa/inet.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <hb_media_codec.h>

#define CHECK(call) do { int code = (call); if (code) { fprintf(stderr, "%s: %d\n", #call, code); goto cleanup; } } while (0)

int main(int argc, char **argv) {
    if (argc != 5) return 2;
    unsigned width = atoi(argv[1]), height = atoi(argv[2]), fps = atoi(argv[3]), kbps = atoi(argv[4]);
    if (!width || !height || width % 32 || height % 16 || !fps || !kbps) return 2;
    FILE *output = fdopen(dup(STDOUT_FILENO), "wb");
    if (!output || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) return 2;

    media_codec_context_t codec = {0};
    codec.encoder = true;
    codec.codec_id = MEDIA_CODEC_ID_H264;
    mc_video_codec_enc_params_t *params = &codec.video_enc_params;
    params->width = width;
    params->height = height;
    params->pix_fmt = MC_PIXEL_FORMAT_NV12;
    params->bitstream_buf_size = (width * height * 3 / 2 + 1023) & ~1023;
    params->frame_buf_count = 3;
    params->bitstream_buf_count = 3;
    params->gop_params.gop_preset_idx = 9; // I/P only, one reference, no frame reorder
    params->h264_enc_config.h264_profile = MC_H264_PROFILE_BP;
    params->h264_enc_config.h264_level = MC_H264_LEVEL3_1;
    params->rc_params.mode = MC_AV_RC_MODE_H264CBR;
    int initialized = 0, started = 0, status = 1;
    CHECK(hb_mm_mc_get_rate_control_config(&codec, &params->rc_params));
    mc_h264_cbr_params_t *rc = &params->rc_params.h264_cbr_params;
    rc->frame_rate = fps;
    rc->intra_period = fps;
    rc->bit_rate = kbps;
    rc->vbv_buffer_size = 80;
    rc->min_qp_I = 10;
    rc->min_qp_P = 10;
    rc->max_qp_I = 44;
    rc->max_qp_P = 44;
    CHECK(hb_mm_mc_initialize(&codec));
    initialized = 1;
    CHECK(hb_mm_mc_configure(&codec));
    mc_av_codec_startup_params_t startup = {0};
    CHECK(hb_mm_mc_start(&codec, &startup));
    started = 1;

    unsigned frame = 0;
    for (;;) {
        media_codec_buffer_t input = {0}, encoded = {0};
        media_codec_output_buffer_info_t info = {0};
        CHECK(hb_mm_mc_dequeue_input_buffer(&codec, &input, 600));
        size_t pixels = width * height;
        if (fread(input.vframe_buf.vir_ptr[0], 1, pixels, stdin) != pixels ||
            fread(input.vframe_buf.vir_ptr[1], 1, pixels / 2, stdin) != pixels / 2) {
            status = feof(stdin) ? 0 : 1;
            break;
        }
        input.type = MC_VIDEO_FRAME_BUFFER;
        input.vframe_buf.width = width;
        input.vframe_buf.height = height;
        input.vframe_buf.pix_fmt = MC_PIXEL_FORMAT_NV12;
        input.vframe_buf.size = pixels * 3 / 2;
        if (frame++ % fps == 0) CHECK(hb_mm_mc_request_idr_header(&codec, 1));
        CHECK(hb_mm_mc_queue_input_buffer(&codec, &input, 600));
        CHECK(hb_mm_mc_dequeue_output_buffer(&codec, &encoded, &info, 600));
        uint32_t size = htonl(encoded.vstream_buf.size);
        bool failed = fwrite(&size, sizeof(size), 1, output) != 1 ||
                      fwrite(encoded.vstream_buf.vir_ptr, 1, encoded.vstream_buf.size, output) != encoded.vstream_buf.size ||
                      fflush(output) != 0;
        CHECK(hb_mm_mc_queue_output_buffer(&codec, &encoded, 600));
        if (failed) break;
    }
cleanup:
    if (started) hb_mm_mc_stop(&codec);
    if (initialized) hb_mm_mc_release(&codec);
    fclose(output);
    return status;
}
