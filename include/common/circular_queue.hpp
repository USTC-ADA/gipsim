#ifndef COMMON_CIRCULAR_QUEUE_HPP
#define COMMON_CIRCULAR_QUEUE_HPP

#include <cstddef>
#include <iterator>
#include <memory>
#include <type_traits>
#include <utility>

namespace common {

template <typename T> class CircularQueue {
private:
    const std::size_t capacity_;
    size_t begin_, end_;
    std::unique_ptr<T[]> elements_;

public:
    CircularQueue(size_t capacity) : capacity_(capacity), begin_(0), end_(0), elements_(std::make_unique<T[]>(capacity + 1)) {}

    template <bool IsReverse, bool IsConst> class Iterator {
    public:
        using iterator_category = std::bidirectional_iterator_tag;
        using value_type = T;
        using pointer = std::conditional_t<IsConst, const T *, T *>;
        using reference = std::conditional_t<IsConst, const T &, T &>;
        using difference_type = std::ptrdiff_t;

    private:
        pointer current_ = nullptr;
        pointer front_ = nullptr, tail_ = nullptr;

        inline void advance_() noexcept {
            if constexpr (IsReverse) { current_ = current_ == front_ ? tail_ : current_ - 1; }
            else { current_ = current_ == tail_ ? front_ : current_ + 1; }
        }
        inline void retreat_() noexcept {
            if constexpr (IsReverse) { current_ = current_ == tail_ ? front_ : current_ + 1; }
            else { current_ = current_ == front_ ? tail_ : current_ - 1; }
        }

    public:
        inline Iterator() = default;
        inline Iterator(const Iterator &) = default;
        inline Iterator(Iterator &&) = default;
        inline Iterator & operator=(const Iterator &) = default;
        inline Iterator & operator=(Iterator &&) = default;

        inline Iterator(size_t idx, std::conditional_t<IsConst, const CircularQueue *, CircularQueue *> host_ptr) {
            auto base = host_ptr->elements_.get();
            current_ = base + idx;
            front_ = base;
            tail_ = base + host_ptr->capacity_;
        }

        inline reference operator*() const noexcept { return *current_; }
        inline pointer operator->() const noexcept { return current_; }
        inline bool operator!=(const Iterator<IsReverse, IsConst> & rhs) const noexcept { return current_ != rhs.current_; }
        inline bool operator==(const Iterator<IsReverse, IsConst> & rhs) const noexcept { return current_ == rhs.current_; }

        inline Iterator & operator++() noexcept {
            advance_();
            return *this;
        }
        inline Iterator operator++(int) noexcept {
            auto ret = *this;
            advance_();
            return ret;
        }
        inline Iterator & operator--() noexcept {
            retreat_();
            return *this;
        }
        inline Iterator operator--(int) noexcept {
            auto ret = *this;
            retreat_();
            return ret;
        }
    };

    Iterator<false, false> begin() noexcept { return Iterator<false, false>(begin_, this); }
    Iterator<false, false> end() noexcept { return Iterator<false, false>(end_, this); }

    Iterator<true, false> rbegin() noexcept { return Iterator<true, false>(end_ == 0 ? capacity_ : end_ - 1, this); }
    Iterator<true, false> rend() noexcept { return Iterator<true, false>(begin_ == 0 ? capacity_ : begin_ - 1, this); }

    Iterator<false, true> begin() const noexcept { return Iterator<false, true>(begin_, this); }
    Iterator<false, true> end() const noexcept { return Iterator<false, true>(end_, this); }

    Iterator<true, true> rbegin() const noexcept { return Iterator<true, true>(end_ == 0 ? capacity_ : end_ - 1, this); }
    Iterator<true, true> rend() const noexcept { return Iterator<true, true>(begin_ == 0 ? capacity_ : begin_ - 1, this); }

    T & front() noexcept { return elements_[begin_]; }
    T & tail() noexcept { return elements_[end_ == 0 ? capacity_ : end_ - 1]; }
    const T & front() const noexcept { return elements_[begin_]; }
    const T & tail() const noexcept { return elements_[end_ == 0 ? capacity_ : end_ - 1]; }

    bool empty() const noexcept { return begin_ == end_; }
    bool full() const noexcept { return begin_ - end_ == 1 || (begin_ == 0 && end_ == capacity_); }

    // 调用方负责在非满时 push、非空时 pop；队列不再隐式覆盖最老条目。
    template <typename U> Iterator<false, false> push(U && value) {
        elements_[end_] = std::forward<U>(value);
        auto ret = Iterator<false, false>(end_, this);
        end_ = end_ == capacity_ ? 0 : end_ + 1;
        return ret;
    }
    Iterator<false, false> push() {
        auto ret = Iterator<false, false>(end_, this);
        end_ = end_ == capacity_ ? 0 : end_ + 1;
        return ret;
    }
    void pop() { begin_ = begin_ == capacity_ ? 0 : begin_ + 1; }

    void clear() noexcept {
        begin_ = 0;
        end_ = 0;
    }

    T * storage_data() noexcept { return elements_.get(); }
    const T * storage_data() const noexcept { return elements_.get(); }

    size_t size() const { return end_ >= begin_ ? end_ - begin_ : end_ + capacity_ + 1 - begin_; }
};

} // namespace common

#endif // COMMON_CIRCULAR_QUEUE_HPP
