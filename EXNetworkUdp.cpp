#include "EXNetwork.h"

#ifdef HAS_EXNETWORK
#include "EXNetworkUdp.h"
#include "DIAG.h"

#ifdef ARDUINO_ARCH_ESP32
#include <freertos/semphr.h>
static SemaphoreHandle_t udpMutex = nullptr;
class UdpQueueLock {
public:
  UdpQueueLock() { if (udpMutex) xSemaphoreTake(udpMutex, portMAX_DELAY); }
  ~UdpQueueLock() { if (udpMutex) xSemaphoreGive(udpMutex); }
};
#else
class UdpQueueLock {
public:
  UdpQueueLock() {}
};
#endif

namespace {
constexpr size_t UDP_BATCH_MAX_SIZE = 1460;
#ifdef ARDUINO_ARCH_ESP32
constexpr size_t UDP_RECYCLE_KEEP_IDLE = 16;
#else
constexpr size_t UDP_RECYCLE_KEEP_IDLE = 4;
#endif


struct PooledUdpPacket {
  EXNetworkUdpPacket packet;
  PooledUdpPacket *next;
};

PooledUdpPacket *firstPending = nullptr;
PooledUdpPacket *lastPending = nullptr;
PooledUdpPacket *firstRecycled = nullptr;
PooledUdpPacket *currentlyProcessing = nullptr;
size_t allocatedCount = 0;
size_t recycledCount = 0;
unsigned long dropped = 0;
}

bool EXNetworkUdp::setup() {
#ifdef ARDUINO_ARCH_ESP32
  if (!udpMutex) udpMutex = xSemaphoreCreateMutex();
  if (!udpMutex) {
    DIAG(F("UDP queue mutex allocation failed"));
    return false;
  }
#endif
  return true;
}

bool EXNetworkUdp::addPacket(bool incoming, const IPAddress &ip, uint16_t port,
                             const unsigned char *data, size_t length) {
  if (!data || !length || length > EXNETWORK_UDP_MAX_SIZE) return false;

  UdpQueueLock lock;

  // Outbound packets merge into the tail packet only if destination matches and fits in MTU.
  // Inbound packets never merge so datagram boundaries and FIFO order are strictly preserved.
  if (!incoming && lastPending && !lastPending->packet.incoming &&
      lastPending->packet.remoteIP == ip && lastPending->packet.port == port &&
      lastPending->packet.length + length <= UDP_BATCH_MAX_SIZE) {
    memcpy(lastPending->packet.data + lastPending->packet.length, data, length);
    lastPending->packet.length += length;
    lastPending->packet.data[lastPending->packet.length] = 0;
    return true;
  }

  PooledUdpPacket *node = firstRecycled;
  if (node) {
    firstRecycled = node->next;
    --recycledCount;
  } else {
    node = new PooledUdpPacket;
    if (!node) {
      ++dropped;
      return false;
    }
    ++allocatedCount;
    DIAG(F("UDP Queue allocated=%u"), (unsigned int)allocatedCount);
  }

  node->next = nullptr;
  node->packet.length = length;
  node->packet.incoming = incoming;
  node->packet.remoteIP = ip;
  node->packet.port = port;
  memcpy(node->packet.data, data, length);
  node->packet.data[length] = 0;

  if (lastPending) {
    lastPending->next = node;
  } else {
    firstPending = node;
  }
  lastPending = node;
  return true;
}

void EXNetworkUdp::clear() {
  UdpQueueLock lock;
  while (firstPending) {
    PooledUdpPacket *node = firstPending;
    firstPending = node->next;
    node->next = firstRecycled;
    firstRecycled = node;
    ++recycledCount;
  }
  lastPending = nullptr;
}

unsigned long EXNetworkUdp::takeDroppedCount() {
  UdpQueueLock lock;
  unsigned long result = dropped;
  dropped = 0;
  return result;
}

EXNetworkUdpPacket *EXNetworkUdp::getPendingPacket() {
  UdpQueueLock lock;

  // Recycle the previous packet (or trim excess recycled buffers when queue is idle)
  if (currentlyProcessing) {
    if (!firstPending && recycledCount >= UDP_RECYCLE_KEEP_IDLE) {
      delete currentlyProcessing;
      --allocatedCount;
    } else {
      currentlyProcessing->next = firstRecycled;
      firstRecycled = currentlyProcessing;
      ++recycledCount;
    }
    currentlyProcessing = nullptr;
  }

  if (!firstPending) return nullptr;

  currentlyProcessing = firstPending;
  firstPending = firstPending->next;
  if (!firstPending) lastPending = nullptr;
  currentlyProcessing->next = nullptr;

  return &currentlyProcessing->packet;
}
#endif
