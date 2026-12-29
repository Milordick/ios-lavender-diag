/* sweet-vided's socket: how an encoder in any process (venc.c) talks to it. Every message is this head and SIZE bytes. */
#include <stdint.h>
#define VIDED_SOCKET "/private/var/sweet-vided.sock"
enum {
	VID_OPEN = 1,           /* v: width, height, pictures a second, codec (4 H.264, 5 HEVC), bits a second, pictures between key pictures;
	                         * answer VID_OPEN: v[0] = 0 when it is ready */
	VID_PICTURE,            /* v: number of an IOSurface (420v or 420f), time in microseconds (low, high), 1 = a key picture is wanted;
	                         * answers: VID_TAKEN (same tag: the surface is free again), later VID_PICTURE (same tag): v[0] = error,
	                         * v[1] = is a key picture, v[2] = bytes of parameter sets, which come before the picture's units; all
	                         * units have their length in 4 bytes in front */
	VID_TAKEN,
	VID_FINISH,             /* answer VID_FINISH when all pictures are out */
	VID_BITS,               /* v: bits a second from now on */
};
struct vid_head { uint32_t kind, size, tag, v[5]; };
