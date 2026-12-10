#pragma once

// Simulated serial port backed by a Linux PTY whose slave (/dev/pts/N) is exposed through an atomic
// symlink under a per-run link_root (outside /dev, /proc, /sys) guarded by an advisory flock on
// "<link>.lock". A held slave descriptor keeps the PTY alive across reader open/close cycles.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace agent_drive::gazebo_sim
{

/// Why `link_root` cannot hold simulated ports (not absolute, no trailing '/', a '.'/'..' step,
/// or under /dev/, /proc/, /sys/); empty when valid.
std::string linkRootRefusal(const std::string &link_root);

class GazeboSerialPtyEndpoint
{
public:
    GazeboSerialPtyEndpoint(std::string link_root, std::string link_path);
    ~GazeboSerialPtyEndpoint();
    GazeboSerialPtyEndpoint(const GazeboSerialPtyEndpoint &)            = delete;
    GazeboSerialPtyEndpoint &operator=(const GazeboSerialPtyEndpoint &) = delete;

    /// Creates the PTY, acquires "<link>.lock", and atomically points `link_path` at the slave.
    bool open(std::string &reason);
    /// Removes the symlink (when it still points to this slave) and lock file, then closes all fds.
    void close();

    /// Non-blocking write toward the reader; returns bytes accepted by the kernel.
    std::size_t write(const uint8_t *bytes, std::size_t count);
    /// Unread bytes queued for the reader (0 when closed).
    std::size_t unreadBytes() const;
    /// Appends bytes sent by the reader toward the simulated device; returns count appended.
    std::size_t readFromReader(std::vector<uint8_t> &out);

    const std::string &linkPath() const { return link_path_; }
    const std::string &slavePath() const { return slave_path_; }
    bool               isOpen() const { return master_fd_ >= 0; }

private:
    bool fail(const std::string &step, const std::string &path, std::string &reason);

    const std::string link_root_;
    const std::string link_path_;
    std::string       slave_path_;
    int               master_fd_     = -1;
    int               held_slave_fd_ = -1;
    int               lock_fd_       = -1;
    bool              lock_held_     = false;
};

}  // namespace agent_drive::gazebo_sim
