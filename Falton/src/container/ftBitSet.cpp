//
// Created by Kevin Yu on 3/19/16.
//

#include <falton/container/ftBitSet.h>
#include <cstring>

uint32 ftBitSet::table_index(int index) {
    return index/8;
}

uint32 ftBitSet::table_offset(int index) {
    return index%8;
}

void ftBitSet::init(uint32 size) {
    nChar = (size/8) + 1;

    bitTable = new char [nChar];
    capacity = nChar * 8;
    memset(bitTable, 0, sizeof(char) * nChar);
}

void ftBitSet::cleanup() {
    delete[] bitTable;
    bitTable = nullptr;
    capacity = 0;
    nChar = 0;
}

void ftBitSet::clear() {
    memset(bitTable,0,nChar);
}

bool ftBitSet::test(int index) {
    return bitTable[table_index(index)] & (1 << (table_offset(index)));
}

void ftBitSet::on(int index) {
    bitTable[table_index(index)] |= (1 << (table_offset(index)));
}

void ftBitSet::off(int index) {
    bitTable[table_index(index)] &= (~(1 << (table_offset(index))));
}

void ftBitSet::resize(int size) {
    nChar = (size/8) + 1;

    uint32 nBytesToCopy = nChar;
    if (nChar > capacity/8) nBytesToCopy = capacity/8;

    char *oldBitTable = bitTable;
    bitTable = new char [nChar];

    memcpy(bitTable, oldBitTable, nBytesToCopy);
    if (nChar > nBytesToCopy) {
        memset(bitTable + nBytesToCopy, 0, nChar - nBytesToCopy);
    }

    delete[] oldBitTable;

    capacity = nChar * 8;
}

uint32 ftBitSet::getCapacity() {
    return capacity;
}