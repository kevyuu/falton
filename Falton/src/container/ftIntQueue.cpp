//
// Created by Kevin Yu on 3/12/16.
//

#include <falton/container/ftIntQueue.h>
#include <cstring>

void ftIntQueue::init(){
    this->front = 0;
    this->end = -1;
    this->size = 0;

    this->capacity = 64;
    this->handle = new uint32[this->capacity];
}

void ftIntQueue::cleanup() {
    delete[] this->handle;
    this->handle = nullptr;
    this->capacity = 0;
    this->size = 0;
}

void ftIntQueue::push(uint32 handle) {
    if (this->size == this->capacity) {
        uint32 oldCapacity = this->capacity;
        uint32 *oldHandle = this->handle;
        this->capacity = oldCapacity * 2;
        this->handle = new uint32[this->capacity];
        uint32 tailCount = oldCapacity - this->front;
        memcpy(this->handle, oldHandle + this->front, tailCount * sizeof(uint32));
        if (this->front > 0) {
            memcpy(this->handle + tailCount, oldHandle, this->front * sizeof(uint32));
        }
        this->front = 0;
        this->end = this->size - 1;

        delete[] oldHandle;
    }

    this->end += 1;
    if (this->end == this->capacity) this->end = 0;
    this->handle[this->end] = handle;
    ++this->size;
}

uint32 ftIntQueue::pop() {
    uint32 frontValue = this->handle[this->front];
    this->front += 1;
    if (this->front == this->capacity) this->front = 0;
    --this->size;
    return frontValue;
}

uint32 ftIntQueue::getSize() {
    return size;
}
