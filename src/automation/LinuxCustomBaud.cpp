#include <cstdint>
#include <string>

#ifdef __linux__
#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <sys/ioctl.h>
#endif

namespace tether::automation::detail {

/**Linux-only custom baud programming using termios2/BOTHER.
   Kept in a separate translation unit because <asm/termbits.h> and
   <termios.h> intentionally cannot be included together. */
bool setLinuxCustomBaud(int fd, uint32_t baud, std::string* error) {
#ifdef __linux__
    termios2 tio{};
    if (::ioctl(fd, TCGETS2, &tio) != 0) {
        if (error) *error = std::string("TCGETS2: ") + std::strerror(errno);
        return false;
    }
    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = baud;
    tio.c_ospeed = baud;
    if (::ioctl(fd, TCSETS2, &tio) != 0) {
        if (error) *error = std::string("TCSETS2 custom baud: ") + std::strerror(errno);
        return false;
    }
    return true;
#else
    (void)fd; (void)baud;
    if (error) *error = "custom baud rates require Linux termios2";
    return false;
#endif
}

} // namespace tether::automation::detail
