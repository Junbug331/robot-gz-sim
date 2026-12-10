#include "gazebo_sim/GazeboSerialPtyEndpoint.h"

#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace agent_drive::gazebo_sim
{

namespace
{

bool startsWith(const std::string &text, const std::string &prefix) { return text.rfind(prefix, 0) == 0; }

bool makeParents(const std::string &path)
{
    for (std::size_t slash = path.find('/', 1); slash != std::string::npos; slash = path.find('/', slash + 1))
    {
        const std::string dir = path.substr(0, slash);
        if (::mkdir(dir.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
    return true;
}

}  // namespace

std::string linkRootRefusal(const std::string &link_root)
{
    if (link_root.empty() || link_root.front() != '/' || link_root.back() != '/')
        return "link root '" + link_root + "' is not an absolute folder path ending in '/'";
    if (link_root.find("/../") != std::string::npos || link_root.find("/./") != std::string::npos)
        return "link root '" + link_root + "' has a '.' or '..' step";
    for (const char *system_prefix : {"/dev/", "/proc/", "/sys/"})
        if (startsWith(link_root, system_prefix)) return "link root '" + link_root + "' lies under " + system_prefix;
    return "";
}

GazeboSerialPtyEndpoint::GazeboSerialPtyEndpoint(std::string link_root, std::string link_path)
    : link_root_(std::move(link_root)), link_path_(std::move(link_path))
{}

GazeboSerialPtyEndpoint::~GazeboSerialPtyEndpoint() { close(); }

bool GazeboSerialPtyEndpoint::fail(const std::string &step, const std::string &path, std::string &reason)
{
    const int err = errno;
    reason        = step + " '" + path + "' failed: " + std::strerror(err);
    close();
    return false;
}

bool GazeboSerialPtyEndpoint::open(std::string &reason)
{
    if (isOpen()) return true;
    reason = linkRootRefusal(link_root_);
    if (!reason.empty()) return false;

    const std::string link_name = startsWith(link_path_, link_root_) ? link_path_.substr(link_root_.size()) : "";
    if (link_name.empty() || link_name == "." || link_name == ".." || link_name.find('/') != std::string::npos)
    {
        reason = "link '" + link_path_ + "' is not a file name under " + link_root_;
        return false;
    }
    if (!makeParents(link_path_)) return fail("mkdir for", link_path_, reason);

    const std::string lock_path = link_path_ + ".lock";
    lock_fd_                    = ::open(lock_path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (lock_fd_ < 0) return fail("open lock", lock_path, reason);
    if (::flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) return fail("lock (another bridge holds it)", lock_path, reason);
    lock_held_ = true;

    struct stat existing{};
    if (::lstat(link_path_.c_str(), &existing) == 0 && !S_ISLNK(existing.st_mode))
    {
        errno = EEXIST;
        return fail("replace (not a symbolic link)", link_path_, reason);
    }

    master_fd_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (master_fd_ < 0) return fail("posix_openpt", "/dev/ptmx", reason);
    if (::grantpt(master_fd_) != 0) return fail("grantpt", "/dev/ptmx", reason);
    if (::unlockpt(master_fd_) != 0) return fail("unlockpt", "/dev/ptmx", reason);

    char name[PATH_MAX] = {};
    if (::ptsname_r(master_fd_, name, sizeof name) != 0) return fail("ptsname_r", "/dev/ptmx", reason);
    slave_path_ = name;

    held_slave_fd_ = ::open(slave_path_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    if (held_slave_fd_ < 0) return fail("open", slave_path_, reason);
    termios line{};
    if (::tcgetattr(held_slave_fd_, &line) != 0) return fail("tcgetattr", slave_path_, reason);
    ::cfmakeraw(&line);
    if (::tcsetattr(held_slave_fd_, TCSANOW, &line) != 0) return fail("tcsetattr", slave_path_, reason);

    const std::string staged = link_path_ + ".new";
    ::unlink(staged.c_str());
    if (::symlink(slave_path_.c_str(), staged.c_str()) != 0) return fail("symlink", staged, reason);
    if (::rename(staged.c_str(), link_path_.c_str()) != 0) return fail("rename onto", link_path_, reason);
    return true;
}

void GazeboSerialPtyEndpoint::close()
{
    if (!slave_path_.empty())
    {
        char          target[PATH_MAX] = {};
        const ssize_t length           = ::readlink(link_path_.c_str(), target, sizeof target - 1);
        if (length > 0 && slave_path_ == std::string(target, static_cast<std::size_t>(length)))
            ::unlink(link_path_.c_str());
    }
    if (lock_held_) ::unlink((link_path_ + ".lock").c_str());
    lock_held_ = false;
    for (int *fd : {&held_slave_fd_, &master_fd_, &lock_fd_})
    {
        if (*fd >= 0) ::close(*fd);
        *fd = -1;
    }
    slave_path_.clear();
}

std::size_t GazeboSerialPtyEndpoint::write(const uint8_t *bytes, std::size_t count)
{
    std::size_t written = 0;
    while (master_fd_ >= 0 && written < count)
    {
        const ssize_t n = ::write(master_fd_, bytes + written, count - written);
        if (n > 0)
        {
            written += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    return written;
}

std::size_t GazeboSerialPtyEndpoint::unreadBytes() const
{
    int queued = 0;
    if (held_slave_fd_ < 0 || ::ioctl(held_slave_fd_, FIONREAD, &queued) != 0 || queued < 0) return 0;
    return static_cast<std::size_t>(queued);
}

std::size_t GazeboSerialPtyEndpoint::readFromReader(std::vector<uint8_t> &out)
{
    std::size_t total = 0;
    uint8_t     chunk[256];
    while (master_fd_ >= 0)
    {
        const ssize_t n = ::read(master_fd_, chunk, sizeof chunk);
        if (n > 0)
        {
            out.insert(out.end(), chunk, chunk + n);
            total += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        break;
    }
    return total;
}

}  // namespace agent_drive::gazebo_sim
