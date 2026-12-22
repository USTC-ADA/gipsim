#ifndef COMMON_FILE_HPP
#define COMMON_FILE_HPP

#include "common/log.hpp"
#include "common/pointer.hpp"
#include <cstddef>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <type_traits>
#include <unistd.h>
#include <utility>

namespace common {

template <typename T>
requires std::is_trivially_copyable_v<T>
class FileWriter {
private:
    // * so that no element will spans across chunk boundaries
    constexpr inline static size_t CHUNK_SIZE = sizeof(T) * 4'096;

    std::string filename_;

    int fd_ = -1;
    std::unique_ptr<std::byte[]> chunk_;

    mutable size_t chunk_base_ = 0;
    mutable size_t chunk_offset_ = 0;

public:
    FileWriter() = default;
    FileWriter(std::string filename) { open(std::move(filename)); }
    FileWriter(FileWriter && from)
        : filename_(std::move(from.filename_)),
          fd_(from.fd_),
          chunk_(std::move(from.chunk_)),
          chunk_base_(from.chunk_base_),
          chunk_offset_(from.chunk_offset_) {
        from.fd_ = -1;
    }
    FileWriter & operator=(FileWriter && from) {
        if (this == &from) { return *this; }

        close();

        filename_ = std::move(from.filename_);
        fd_ = from.fd_;
        chunk_ = std::move(from.chunk_);
        chunk_base_ = from.chunk_base_;
        chunk_offset_ = from.chunk_offset_;

        from.fd_ = -1;

        return *this;
    }
    ~FileWriter() { close(); }

    void open(std::string filename) {
        close();

        filename_ = std::move(filename);
        fd_ = ::open(filename_.c_str(), O_CREAT | O_TRUNC | O_RDWR, 0644);
        if (fd_ < 0) [[unlikely]] { LOG_FATAL("Cannot open file: {}", filename_); }

        if (chunk_ == nullptr) { chunk_ = std::make_unique<std::byte[]>(CHUNK_SIZE); }
        chunk_base_ = 0;
        chunk_offset_ = 0;
    }
    void close() {
        if (fd_ >= 0) {
            if (chunk_offset_ != 0 && pwrite(fd_, chunk_.get(), chunk_offset_, static_cast<off_t>(chunk_base_)) != static_cast<ssize_t>(chunk_offset_))
                [[unlikely]] {
                LOG_FATAL("FileWriter<ByteFilePolicy>: write file '{}' failed", filename_);
            }
            if (ftruncate(fd_, static_cast<off_t>(chunk_base_ + chunk_offset_)) < 0) [[unlikely]] { LOG_FATAL("Cannot truncate file: {}", filename_); }

            ::close(fd_);
            fd_ = -1;
        }
    }

    void append(const T & value) const {
        if (chunk_offset_ == CHUNK_SIZE) [[unlikely]] {
            if (pwrite(fd_, chunk_.get(), CHUNK_SIZE, static_cast<off_t>(chunk_base_)) != static_cast<ssize_t>(CHUNK_SIZE)) {
                LOG_FATAL("FileWriter<ByteFilePolicy>: write file '{}' failed", filename_);
            }

            chunk_base_ += CHUNK_SIZE;
            chunk_offset_ = 0;
        }

        std::memcpy(chunk_.get() + chunk_offset_, &value, sizeof(T));
        chunk_offset_ += sizeof(T);
    }
    void append(std::span<const T> values) const {
        if (values.empty()) return;

        auto src = offset_as<std::byte>(values.data());
        auto size = values.size() * sizeof(T);

        while (chunk_offset_ + size > CHUNK_SIZE) {
            auto consumed_size = CHUNK_SIZE - chunk_offset_;
            std::memcpy(chunk_.get() + chunk_offset_, src, consumed_size);
            src += consumed_size;
            size -= consumed_size;

            if (pwrite(fd_, chunk_.get(), CHUNK_SIZE, static_cast<off_t>(chunk_base_)) != static_cast<ssize_t>(CHUNK_SIZE)) {
                LOG_FATAL("FileWriter<ByteFilePolicy>: write file '{}' failed", filename_);
            }

            chunk_base_ += CHUNK_SIZE;
            chunk_offset_ = 0;
        }

        std::memcpy(chunk_.get() + chunk_offset_, src, size);
        chunk_offset_ += size;
    }
    T peek() const {
        if (chunk_base_ + chunk_offset_ < sizeof(T)) [[unlikely]] { LOG_FATAL("No value available in stream peek."); }
        if (chunk_offset_ == 0) [[unlikely]] {
            chunk_base_ -= CHUNK_SIZE;
            chunk_offset_ = CHUNK_SIZE;

            const auto read_count = pread(fd_, chunk_.get(), CHUNK_SIZE, static_cast<off_t>(chunk_base_));
            if (read_count < 0) { LOG_FATAL("FileWriter<ByteFilePolicy>: read file '{}' failed", filename_); }
        }

        auto value = T();
        std::memcpy(&value, chunk_.get() + chunk_offset_ - sizeof(T), sizeof(T));
        return value;
    }
    void update_peek(const T & value) const {
        if (chunk_base_ + chunk_offset_ < sizeof(T)) [[unlikely]] { LOG_FATAL("No value available in stream peek."); }
        if (chunk_offset_ == 0) [[unlikely]] {
            chunk_base_ -= CHUNK_SIZE;
            chunk_offset_ = CHUNK_SIZE;

            const auto read_count = pread(fd_, chunk_.get(), CHUNK_SIZE, static_cast<off_t>(chunk_base_));
            if (read_count < 0) { LOG_FATAL("FileWriter<ByteFilePolicy>: read file '{}' failed", filename_); }
        }

        std::memcpy(chunk_.get() + chunk_offset_ - sizeof(T), &value, sizeof(T));
    }
    void retreat() const {
        if (chunk_base_ + chunk_offset_ < sizeof(T)) [[unlikely]] { LOG_FATAL("No value available in stream peek."); }
        if (chunk_offset_ == 0) [[unlikely]] {
            chunk_base_ -= CHUNK_SIZE;
            chunk_offset_ = CHUNK_SIZE;

            const auto read_count = pread(fd_, chunk_.get(), CHUNK_SIZE, static_cast<off_t>(chunk_base_));
            if (read_count < 0) { LOG_FATAL("FileWriter<ByteFilePolicy>: read file '{}' failed", filename_); }
        }
        chunk_offset_ -= sizeof(T);
    }
};

template <typename T> class FileReader {
private:
    std::byte * base_ = nullptr;
    size_t size_ = 0;

    inline static const auto & logger_ = Logger::get("file_reader");

public:
    FileReader(const std::filesystem::path & filename, bool sequential = false) {
        // open file
        auto fd = open(filename.c_str(), O_RDONLY);
        if (fd < 0) { logger_.fatal("cannot open file: '{}'", filename.string()); }

        // get file size_
        struct stat st;
        if (fstat(fd, &st) < 0) { logger_.fatal("cannot fstat file: '{}'", filename.string()); }
        size_ = st.st_size;

        // mmap
        if (size_ != 0) {
            const auto protection = std::is_const_v<T> ? PROT_READ : PROT_READ | PROT_WRITE;
            base_ = reinterpret_cast<std::byte *>(mmap(nullptr, size_, protection, MAP_PRIVATE, fd, 0));
            if (base_ == MAP_FAILED) { logger_.fatal("cannot mmap file: '{}'", filename.string()); }
            // hint OS to preload for huge sequential files
            if (sequential) madvise(base_, size_, MADV_SEQUENTIAL);
        }

        // file descriptor is no more needed
        close(fd);
    }
    FileReader(FileReader && from) noexcept : base_(from.base_), size_(from.size_) { from.base_ = nullptr; }
    FileReader & operator=(FileReader && from) {
        if (this != &from) {
            if (base_) { munmap(base_, size_); }

            base_ = from.base_;
            size_ = from.size_;

            from.base_ = nullptr;
        }

        return *this;
    }
    ~FileReader() {
        if (base_) {
            munmap(base_, size_);
            base_ = nullptr;
        }
    }

    T & operator[](size_t idx) const { return reinterpret_cast<T *>(base_)[idx]; }

    T * begin() const { return reinterpret_cast<T *>(base_); }
    T * end() const { return reinterpret_cast<T *>(base_ + size_); }

    size_t size() const { return size_ / sizeof(T); }

    std::span<T> as_span() const { return std::span(begin(), end()); }
};

} // namespace common

#endif // COMMON_FILE_HPP
