// EXPERIMENT: make Doosan's driver report the Mac's IP in its login message.
//
// Doosan's DRFL library sends its own socket address (getsockname) inside the encrypted
// login packet. Inside Docker Desktop that address is the container's private 172.x IP,
// while the controller sees the connection coming from the Mac. This shim changes the
// address that getsockname() reports for connections to the controller port (12345)
// to DRFL_FAKE_IP (and DRFL_FAKE_PORT if set). Nothing else is changed.
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <dlfcn.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>

static int (*real_getsockname)(int, struct sockaddr *, socklen_t *);

int getsockname(int fd, struct sockaddr *addr, socklen_t *len) {
    if (!real_getsockname) real_getsockname = dlsym(RTLD_NEXT, "getsockname");
    int rc = real_getsockname(fd, addr, len);
    const char *fake = getenv("DRFL_FAKE_IP");
    if (rc != 0 || !fake || !addr || addr->sa_family != AF_INET) return rc;

    struct sockaddr_in peer; socklen_t plen = sizeof(peer);
    const char *ports = getenv("DRFL_PORT");
    int ctrl_port = ports ? atoi(ports) : 12345;
    if (getpeername(fd, (struct sockaddr *)&peer, &plen) != 0 || peer.sin_family != AF_INET ||
        ntohs(peer.sin_port) != ctrl_port) return rc;

    struct sockaddr_in *in = (struct sockaddr_in *)addr;
    char before[INET_ADDRSTRLEN]; inet_ntop(AF_INET, &in->sin_addr, before, sizeof(before));
    unsigned short port_before = ntohs(in->sin_port);
    inet_pton(AF_INET, fake, &in->sin_addr);
    const char *fport = getenv("DRFL_FAKE_PORT");
    if (fport) in->sin_port = htons((unsigned short)atoi(fport));
    fprintf(stderr, "[drfl-shim] login address %s:%u reported as %s:%u\n",
            before, port_before, fake, ntohs(in->sin_port));
    return rc;
}
