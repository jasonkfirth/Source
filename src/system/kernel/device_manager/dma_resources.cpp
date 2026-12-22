/*
 * Copyright 2008-2011, Ingo Weinhold, ingo_weinhold@gmx.de.
 * Copyright 2008, Axel Dörfler, axeld@pinc-software.de.
 * Distributed under the terms of the MIT License.
 */


#include "dma_resources.h"

#include <stdint.h>

#include <device_manager.h>

#include <kernel.h>
#include <util/AutoLock.h>
#include <vm/vm.h>

#include "IORequest.h"


//#define TRACE_DMA_RESOURCE
#ifdef TRACE_DMA_RESOURCE
#	define TRACE(x...) dprintf(x)
#else
#	define TRACE(x...) ;
#endif


extern device_manager_info gDeviceManagerModule;

const phys_size_t kMaxBounceBufferSize = 4 * B_PAGE_SIZE;


DMABuffer*
DMABuffer::Create(size_t count)
{
	if (count == 0 || count >= UINT32_MAX / sizeof(generic_io_vec)
		|| count - 1 > (SIZE_MAX - sizeof(DMABuffer)) / sizeof(generic_io_vec))
		return NULL;

	DMABuffer* buffer = (DMABuffer*)malloc(
		sizeof(DMABuffer) + sizeof(generic_io_vec) * (count - 1));
	if (buffer == NULL)
		return NULL;

	buffer->fCapacity = static_cast<uint32>(count);
	buffer->fVecCount = static_cast<uint32>(count);
	buffer->fBounceBuffer = NULL;
	return buffer;
}


void
DMABuffer::SetVecCount(uint32 count)
{
	ASSERT(count <= fCapacity);
	fVecCount = count;
}


void
DMABuffer::AddVec(generic_addr_t base, generic_size_t size)
{
	ASSERT(fVecCount < fCapacity);

	generic_io_vec& vec = fVecs[fVecCount++];
	vec.base = base;
	vec.length = size;
}


bool
DMABuffer::UsesBounceBufferAt(uint32 index)
{
	if (index >= fVecCount || fBounceBuffer == NULL)
		return false;

	return fVecs[index].base >= fBounceBuffer->physical_address
		&& fVecs[index].base - fBounceBuffer->physical_address
			< fBounceBuffer->size;
}


void
DMABuffer::Dump() const
{
	kprintf("DMABuffer at %p\n", this);

	if (fBounceBuffer != NULL) {
		kprintf("  bounce buffer:      %p (physical %#" B_PRIxPHYSADDR ")\n",
			fBounceBuffer->address, fBounceBuffer->physical_address);
		kprintf("  bounce buffer size: %" B_PRIxPHYSADDR "\n",
			fBounceBuffer->size);
	}
	kprintf("  vecs:               %" B_PRIu32 "\n", fVecCount);

	for (uint32 i = 0; i < fVecCount; i++) {
		kprintf("    [%" B_PRIu32 "] %#" B_PRIxGENADDR ", %" B_PRIuGENADDR "\n",
			i, fVecs[i].base, fVecs[i].length);
	}
}


//	#pragma mark -


DMAResource::DMAResource()
	:
	fBlockSize(0),
	fScratchVecs(NULL)
{
	mutex_init(&fLock, "dma resource");
}


DMAResource::~DMAResource()
{
	mutex_lock(&fLock);
	// The owner must join its scheduler and recycle all operations first.
	// Every cached bounce buffer owns exactly one contiguous VM area.
	while (DMABuffer* buffer = fDMABuffers.RemoveHead())
		free(buffer);
	while (DMABounceBuffer* buffer = fBounceBuffers.RemoveHead()) {
		delete_area(area_for(buffer->address));
		delete buffer;
	}
	free(fScratchVecs);
	mutex_destroy(&fLock);
}


status_t
DMAResource::Init(device_node* node, generic_size_t blockSize,
	uint32 bufferCount, uint32 bounceBufferCount)
{
	dma_restrictions restrictions;
	memset(&restrictions, 0, sizeof(dma_restrictions));

	// TODO: add DMA attributes instead of reusing block_io's

	uint32 value;
	if (gDeviceManagerModule.get_attr_uint32(node,
			B_DMA_ALIGNMENT, &value, true) == B_OK)
		restrictions.alignment = (generic_size_t)value + 1;

	if (gDeviceManagerModule.get_attr_uint32(node,
			B_DMA_BOUNDARY, &value, true) == B_OK)
		restrictions.boundary = (generic_size_t)value + 1;

	if (gDeviceManagerModule.get_attr_uint32(node,
			B_DMA_MAX_SEGMENT_BLOCKS, &value, true) == B_OK)
		restrictions.max_segment_size = (generic_size_t)value * blockSize;

	if (gDeviceManagerModule.get_attr_uint32(node,
			B_DMA_MAX_TRANSFER_BLOCKS, &value, true) == B_OK)
		restrictions.max_transfer_size = (generic_size_t)value * blockSize;

	if (gDeviceManagerModule.get_attr_uint32(node,
			B_DMA_MAX_SEGMENT_COUNT, &value, true) == B_OK)
		restrictions.max_segment_count = value;

	uint64 value64;
	if (gDeviceManagerModule.get_attr_uint64(node,
			B_DMA_LOW_ADDRESS, &value64, true) == B_OK) {
		restrictions.low_address = value64;
	}

	if (gDeviceManagerModule.get_attr_uint64(node,
			B_DMA_HIGH_ADDRESS, &value64, true) == B_OK) {
		restrictions.high_address = value64;
	}

	return Init(restrictions, blockSize, bufferCount, bounceBufferCount);
}


status_t
DMAResource::Init(const dma_restrictions& restrictions,
	generic_size_t blockSize, uint32 bufferCount, uint32 bounceBufferCount)
{
	// Translation aligns offsets with a mask. A non-power-of-two block
	// size or alignment would silently select the wrong disk sector.
	if (fBlockSize != 0 || bufferCount == 0 || bufferCount > INT32_MAX
		|| (blockSize & (blockSize - 1)) != 0
		|| (restrictions.alignment & (restrictions.alignment - 1)) != 0
		|| restrictions.alignment > max_c(blockSize, 1)
		|| restrictions.max_segment_count > INT32_MAX) {
		return B_BAD_VALUE;
	}

	fRestrictions = restrictions;
	fBlockSize = blockSize == 0 ? 1 : blockSize;
	fBufferCount = bufferCount;
	fBounceBufferCount = bounceBufferCount;
	fBounceBufferSize = 0;

	if (fRestrictions.high_address == 0)
		fRestrictions.high_address = ~(generic_addr_t)0;
	if (fRestrictions.max_segment_count == 0)
		fRestrictions.max_segment_count = 16;
	if (fRestrictions.alignment == 0)
		fRestrictions.alignment = 1;
	if (fRestrictions.max_transfer_size == 0)
		fRestrictions.max_transfer_size = ~(generic_size_t)0;
	if (fRestrictions.max_segment_size == 0)
		fRestrictions.max_segment_size = ~(generic_size_t)0;

	if (_NeedsBoundsBuffers()) {
		// A zero-capacity pool can never recover from B_BUSY. The
		// scheduler would keep retrying a request with no active I/O.
		if (bounceBufferCount == 0)
			return B_BAD_VALUE;

		fBounceBufferSize = min_c(fRestrictions.max_segment_size, kMaxBounceBufferSize)
			* min_c(fRestrictions.max_segment_count, 4);
		if (fBounceBufferSize > kMaxBounceBufferSize)
			fBounceBufferSize = kMaxBounceBufferSize;
		TRACE("DMAResource::Init(): chose bounce buffer size %lu\n",
			fBounceBufferSize);
	}

	dprintf("DMAResource@%p: low/high %" B_PRIxGENADDR "/%" B_PRIxGENADDR
		", max segment count %" B_PRIu32 ", align %" B_PRIuGENADDR ", "
		"boundary %" B_PRIuGENADDR ", max transfer %" B_PRIuGENADDR
		", max segment size %" B_PRIuGENADDR "\n", this,
		fRestrictions.low_address, fRestrictions.high_address,
		fRestrictions.max_segment_count, fRestrictions.alignment,
		fRestrictions.boundary, fRestrictions.max_transfer_size,
		fRestrictions.max_segment_size);

	if (static_cast<size_t>(fRestrictions.max_segment_count)
		> SIZE_MAX / sizeof(generic_io_vec))
		return B_BAD_VALUE;

	fScratchVecs = (generic_io_vec*)malloc(
		sizeof(generic_io_vec) * fRestrictions.max_segment_count);
	if (fScratchVecs == NULL)
		return B_NO_MEMORY;

	for (size_t i = 0; i < fBufferCount; i++) {
		DMABuffer* buffer;
		status_t error = CreateBuffer(&buffer);
		if (error != B_OK)
			return error;

		fDMABuffers.Add(buffer);
	}

	// Byte-addressable, unconstrained transfers need no bounce area.
	if (!_NeedsBoundsBuffers())
		return B_OK;

	// TODO: create bounce buffers in as few areas as feasible
	for (size_t i = 0; i < fBounceBufferCount; i++) {
		DMABounceBuffer* buffer;
		status_t error = CreateBounceBuffer(&buffer);
		if (error != B_OK)
			return error;

		fBounceBuffers.Add(buffer);
	}

	return B_OK;
}


status_t
DMAResource::CreateBuffer(DMABuffer** _buffer)
{
	DMABuffer* buffer = DMABuffer::Create(fRestrictions.max_segment_count);
	if (buffer == NULL)
		return B_NO_MEMORY;

	*_buffer = buffer;
	return B_OK;
}


status_t
DMAResource::CreateBounceBuffer(DMABounceBuffer** _buffer)
{
	void* bounceBuffer = NULL;
	phys_addr_t physicalBase = 0;
	area_id area = -1;
	phys_size_t size = ROUNDUP(fBounceBufferSize, B_PAGE_SIZE);

	virtual_address_restrictions virtualRestrictions = {};
	virtualRestrictions.address_specification = B_ANY_KERNEL_ADDRESS;
	physical_address_restrictions physicalRestrictions = {};
	// The VM rounds the lower bound down to a page. Start at the first
	// page wholly accessible to the device, and reject an empty window.
	if (fRestrictions.low_address > fRestrictions.high_address
		|| fRestrictions.high_address - fRestrictions.low_address < size)
		return B_BAD_VALUE;
	physicalRestrictions.low_address = ROUNDUP(fRestrictions.low_address, B_PAGE_SIZE);
	physicalRestrictions.high_address = fRestrictions.high_address;
	if (physicalRestrictions.low_address > physicalRestrictions.high_address - size)
		return B_BAD_VALUE;
	physicalRestrictions.alignment = fRestrictions.alignment;

	// Keep the pool within a single boundary when the entire area fits.
	// Smaller boundaries are enforced per vector in _AddBounceBuffer().
	const generic_size_t boundary = fRestrictions.boundary;
	if (boundary >= size && (boundary & (boundary - 1)) == 0
		&& (phys_size_t)boundary == boundary) {
		physicalRestrictions.boundary = (phys_size_t)boundary;
	}
	area = create_area_etc(B_SYSTEM_TEAM, "dma buffer", size, B_CONTIGUOUS,
		B_KERNEL_READ_AREA | B_KERNEL_WRITE_AREA, 0, 0, &virtualRestrictions,
		&physicalRestrictions, &bounceBuffer);
	if (area < B_OK)
		return area;

	physical_entry entry;
	status_t error = get_memory_map(bounceBuffer, size, &entry, 1);
	if (error != B_OK) {
		delete_area(area);
		return error;
	}

	physicalBase = entry.address;

	if (entry.size < size || physicalBase < fRestrictions.low_address
		|| physicalBase > fRestrictions.high_address
		|| size > fRestrictions.high_address - physicalBase) {
		delete_area(area);
		return B_BAD_ADDRESS;
	}

	DMABounceBuffer* buffer = new(std::nothrow) DMABounceBuffer;
	if (buffer == NULL) {
		delete_area(area);
		return B_NO_MEMORY;
	}

	buffer->address = bounceBuffer;
	buffer->physical_address = physicalBase;
	buffer->size = size;

	*_buffer = buffer;
	return B_OK;
}


inline void
DMAResource::_RestrictBoundaryAndSegmentSize(generic_addr_t base,
	generic_addr_t& length)
{
	if (length > fRestrictions.max_segment_size)
		length = fRestrictions.max_segment_size;
	if (fRestrictions.boundary > 0) {
		// Subtraction also handles zero length and the highest address.
		generic_size_t remaining = fRestrictions.boundary
			- base % fRestrictions.boundary;
		if (length > remaining)
			length = remaining;
	}
}


void
DMAResource::_CutBuffer(DMABuffer& buffer, phys_addr_t& physicalBounceBuffer,
	phys_size_t& bounceLeft, generic_size_t toCut)
{
	int32 vecCount = buffer.VecCount();
	for (int32 i = vecCount - 1; toCut > 0 && i >= 0; i--) {
		generic_io_vec& vec = buffer.VecAt(i);
		generic_size_t length = vec.length;
		bool inBounceBuffer = buffer.UsesBounceBufferAt(i);

		if (length <= toCut) {
			vecCount--;
			toCut -= length;

			if (inBounceBuffer) {
				bounceLeft += length;
				physicalBounceBuffer -= length;
			}
		} else {
			vec.length -= toCut;

			if (inBounceBuffer) {
				bounceLeft += toCut;
				physicalBounceBuffer -= toCut;
			}
			break;
		}
	}

	buffer.SetVecCount(vecCount);
}


/*!	Adds \a length bytes from the bounce buffer to the DMABuffer \a buffer.
	Takes care of boundary, and segment restrictions. \a length must be aligned.
	If \a fixedLength is requested, this function will fail if it cannot
	satisfy the request.

	\return 0 if the request cannot be satisfied. A fixed-length request
		leaves the buffer unchanged on failure.
	\return >0 the number of bytes added to the buffer.
*/
phys_size_t
DMAResource::_AddBounceBuffer(DMABuffer& buffer,
	phys_addr_t& physicalBounceBuffer, phys_size_t& bounceLeft,
	generic_size_t length, bool fixedLength)
{
	if (bounceLeft < length) {
		if (fixedLength)
			return 0;

		length = bounceLeft;
	}

	phys_size_t bounceUsed = 0;

	uint32 vecCount = buffer.VecCount();
	if (vecCount > 0) {
		// see if we can join the bounce buffer with the previously last vec
		generic_io_vec& vec = buffer.VecAt(vecCount - 1);
		generic_addr_t vecBase = vec.base;
		generic_size_t vecLength = vec.length;

		// Adjacent physical pages can have different owners. Copyback
		// and rollback classify the entire vector by its first address.
		if (buffer.UsesBounceBufferAt(vecCount - 1)
			&& vecBase <= physicalBounceBuffer
			&& physicalBounceBuffer - vecBase == vecLength
			&& length <= ~(generic_size_t)0 - vecLength) {
			vecLength += length;
			_RestrictBoundaryAndSegmentSize(vecBase, vecLength);

			generic_size_t lengthDiff = vecLength - vec.length;
			length -= lengthDiff;

			physicalBounceBuffer += lengthDiff;
			bounceLeft -= lengthDiff;
			bounceUsed += lengthDiff;

			vec.length = vecLength;
		}
	}

	while (length > 0) {
		// We need to add another bounce vec

		if (vecCount == fRestrictions.max_segment_count) {
			if (!fixedLength)
				return bounceUsed;
			// A final partial block may be split by a DMA boundary.
			// Undo even an extension of the previous vector so the
			// remaining list describes only the completed prefix.
			_CutBuffer(buffer, physicalBounceBuffer, bounceLeft, bounceUsed);
			return 0;
		}

		generic_addr_t vecLength = length;
		_RestrictBoundaryAndSegmentSize(physicalBounceBuffer, vecLength);

		buffer.AddVec(physicalBounceBuffer, vecLength);
		vecCount++;

		physicalBounceBuffer += vecLength;
		bounceLeft -= vecLength;
		bounceUsed += vecLength;
		length -= vecLength;
	}

	return bounceUsed;
}


status_t
DMAResource::TranslateNext(IORequest* request, IOOperation* operation,
	generic_size_t maxOperationLength)
{
	if (request == NULL || operation == NULL || fBlockSize == 0)
		return B_BAD_VALUE;
	IOBuffer* buffer = request->Buffer();
	if (buffer == NULL)
		return B_BAD_VALUE;

	// The enclosing block, including any padding, must fit in off_t.
	if (request->Offset() < 0 || request->RemainingBytes() > request->Length()
		|| request->Length() > (uint64_t)INT64_MAX - (uint64_t)request->Offset()) {
		return B_BAD_VALUE;
	}
	const off_t requestEnd = request->Offset() + (off_t)request->Length();
	if ((uint64_t)requestEnd > ((uint64_t)INT64_MAX & ~((uint64_t)fBlockSize - 1)))
		return B_BAD_VALUE;
	off_t originalOffset = requestEnd - (off_t)request->RemainingBytes();
	off_t offset = originalOffset;
	generic_size_t partialBegin = offset & (fBlockSize - 1);

	// current iteration state
	uint32 vecIndex = request->VecIndex();
	generic_size_t vecOffset = request->VecOffset();

	// The transfer includes the partial first block. Subtract its prefix
	// only after checking that the device can transfer a whole block.
	generic_size_t budget = fRestrictions.max_transfer_size;
	if (maxOperationLength != 0) {
		// A short final read still needs one sector. Never relax the
		// device limit or consume data belonging to the next operation.
		if (maxOperationLength < fBlockSize
			&& maxOperationLength >= request->RemainingBytes()) {
			maxOperationLength = fBlockSize;
		}
		budget = min_c(budget, maxOperationLength);
	}
	budget &= ~(fBlockSize - 1);
	if (budget <= partialBegin)
		return B_BAD_VALUE;
	generic_size_t totalLength = min_c(request->RemainingBytes(),
		budget - partialBegin);
	if (totalLength == 0)
		return B_BAD_VALUE;

	MutexLocker locker(fLock);

	// fLock covers translation and Prepare(). Borrow both pool entries
	// until preparation succeeds, so every early return preserves them.
	DMABuffer* dmaBuffer = fDMABuffers.Head();
	if (dmaBuffer == NULL)
		return B_BUSY;

	dmaBuffer->SetVecCount(0);
	dmaBuffer->SetBounceBuffer(NULL);

	generic_io_vec* vecs = NULL;
	uint32 segmentCount = 0;

	TRACE("  offset %" B_PRIdOFF ", remaining size: %lu, block size %lu -> partial: %lu\n",
		offset, request->RemainingBytes(), fBlockSize, partialBegin);

	if (buffer->IsVirtual()) {
		ASSERT(buffer->IsMemoryLocked());

		// Unless we need the bounce buffer anyway, we have to translate the
		// virtual addresses to physical addresses, so we can check the DMA
		// restrictions.
		TRACE("  buffer is virtual %s\n", buffer->IsUser() ? "user" : "kernel");
		// TODO: !partialOperation || totalLength >= fBlockSize
		// TODO: Maybe enforce fBounceBufferSize >= 2 * fBlockSize.
		if (true) {
			generic_size_t transferLeft = totalLength;
			vecs = fScratchVecs;

			TRACE("  create physical map (for %ld vecs)\n", buffer->VecCount());
			for (uint32 i = vecIndex; i < buffer->VecCount(); i++) {
				generic_io_vec& vec = buffer->VecAt(i);
				if (vecOffset > vec.length || (vec.length != 0
						&& vec.length - 1 > ~(generic_addr_t)0 - vec.base)) {
					return B_BAD_VALUE;
				}
				generic_addr_t base = vec.base + vecOffset;
				generic_size_t size = vec.length - vecOffset;
				vecOffset = 0;
				if (size > transferLeft)
					size = transferLeft;

				while (size > 0 && segmentCount
						< fRestrictions.max_segment_count) {
					physical_entry entry;
					uint32 count = 1;
					status_t error = get_memory_map_etc(request->TeamID(),
						(void*)base, size, &entry, &count);
					// B_BUFFER_OVERFLOW supplies a valid first segment for
					// fragmented memory; other errors supply no usable map.
					if (error != B_OK && error != B_BUFFER_OVERFLOW)
						return error;
					if (count != 1 || entry.size == 0 || entry.size > size
						|| entry.address > ~(phys_addr_t)0 - (entry.size - 1))
						return B_BAD_VALUE;

					vecs[segmentCount].base = entry.address;
					vecs[segmentCount].length = entry.size;

					transferLeft -= entry.size;
					base += entry.size;
					size -= entry.size;
					segmentCount++;
				}

				if (transferLeft == 0)
					break;
			}

			totalLength -= transferLeft;
		}

		vecIndex = 0;
		vecOffset = 0;
	} else {
		// We do already have physical addresses.
		if (vecIndex >= buffer->VecCount())
			return B_BAD_VALUE;
		vecs = buffer->Vecs();
		segmentCount = min_c(buffer->VecCount() - vecIndex,
			fRestrictions.max_segment_count);
	}

#ifdef TRACE_DMA_RESOURCE
	TRACE("  physical count %" B_PRIu32 "\n", segmentCount);
	for (uint32 i = 0; i < segmentCount; i++) {
		TRACE("    [%" B_PRIu32 "] %#" B_PRIxGENADDR ", %" B_PRIxGENADDR "\n",
			i, vecs[vecIndex + i].base, vecs[vecIndex + i].length);
	}
#endif

	// check alignment, boundaries, etc. and set vecs in DMA buffer

	// Fetch a bounce buffer we can use for the DMABuffer.
	// TODO: We should do that lazily when needed!
	DMABounceBuffer* bounceBuffer = NULL;
	if (_NeedsBoundsBuffers()) {
		bounceBuffer = fBounceBuffers.Head();
		if (bounceBuffer == NULL)
			return B_BUSY;
	}
	dmaBuffer->SetBounceBuffer(bounceBuffer);

	generic_size_t dmaLength = 0;
	phys_addr_t physicalBounceBuffer = dmaBuffer->PhysicalBounceBufferAddress();
	phys_size_t bounceLeft = fBounceBufferSize;
	generic_size_t transferLeft = totalLength;

	// If the offset isn't block-aligned, use the bounce buffer to bridge the
	// gap to the start of the vec.
	if (partialBegin > 0) {
		generic_size_t length;
		if (request->IsWrite()) {
			// we always need to read in a whole block for the partial write
			length = fBlockSize;
		} else {
			length = (partialBegin + fRestrictions.alignment - 1)
				& ~(fRestrictions.alignment - 1);
		}

		if (_AddBounceBuffer(*dmaBuffer, physicalBounceBuffer, bounceLeft,
				length, true) == 0) {
			TRACE("  adding partial begin failed, length %lu!\n", length);
			return B_BAD_VALUE;
		}

		dmaLength += length;

		generic_size_t transferred = length - partialBegin;
		vecOffset += transferred;
		offset -= partialBegin;

		if (transferLeft > transferred)
			transferLeft -= transferred;
		else
			transferLeft = 0;

		TRACE("  partial begin, using bounce buffer: offset: %" B_PRIdOFF ", length: "
			"%lu\n", offset, length);
	}

	for (uint32 i = vecIndex;
			i < vecIndex + segmentCount && transferLeft > 0;) {
		if (dmaBuffer->VecCount() >= fRestrictions.max_segment_count)
			break;

		const generic_io_vec& vec = vecs[i];
		if (vec.length <= vecOffset) {
			vecOffset -= vec.length;
			i++;
			continue;
		}

		if (vec.length - 1 > ~(generic_addr_t)0 - vec.base)
			return B_BAD_VALUE;
		generic_addr_t base = vec.base + vecOffset;
		// Stop before the boundary and bounce logic can turn an empty
		// vector into a transfer. Check before subtracting to avoid wrap.
		if (dmaLength >= budget)
			break;
		generic_size_t maxLength = min_c(vec.length - vecOffset, transferLeft);
		maxLength = min_c(maxLength, budget - dmaLength);
		generic_size_t length = maxLength;
		_RestrictBoundaryAndSegmentSize(base, length);

		phys_size_t useBounceBufferSize = 0;

		// Check low address: use bounce buffer for range to low address.
		// Check alignment: if not aligned, use bounce buffer for complete vec.
		if (base < fRestrictions.low_address) {
			// A gap below the device window can be much larger than
			// the request. Only bounce the bytes in this vector.
			useBounceBufferSize = min_c(length, fRestrictions.low_address - base);
			TRACE("  vec %" B_PRIu32 ": below low address, using bounce buffer: %lu\n", i,
				useBounceBufferSize);
		} else if (base & (fRestrictions.alignment - 1)) {
			useBounceBufferSize = length;
			TRACE("  vec %" B_PRIu32 ": misalignment, using bounce buffer: %lu\n", i,
				useBounceBufferSize);
		}

		// Enforce high address restriction
		if (base > fRestrictions.high_address)
			useBounceBufferSize = length;
		else if (length > fRestrictions.high_address - base)
			length = fRestrictions.high_address - base;

		// Align length as well
		if (useBounceBufferSize == 0)
			length &= ~(fRestrictions.alignment - 1);

		// If length is 0, use bounce buffer for complete vec.
		if (length == 0) {
			length = maxLength;
			useBounceBufferSize = length;
			TRACE("  vec %" B_PRIu32 ": 0 length, using bounce buffer: %lu\n", i,
				useBounceBufferSize);
		}

		if (useBounceBufferSize > 0) {
			// alignment could still be wrong (we round up here)
			useBounceBufferSize = (useBounceBufferSize
				+ fRestrictions.alignment - 1) & ~(fRestrictions.alignment - 1);

			length = _AddBounceBuffer(*dmaBuffer, physicalBounceBuffer,
				bounceLeft, useBounceBufferSize, false);
			if (length == 0) {
				TRACE("  vec %" B_PRIu32 ": out of bounce buffer space\n", i);
				// We don't have any bounce buffer space left, we need to move
				// this request to the next I/O operation.
				break;
			}
			TRACE("  vec %" B_PRIu32 ": final bounce length: %lu\n", i, length);
		} else {
			TRACE("  vec %" B_PRIu32 ": final length restriction: %lu\n", i, length);
			dmaBuffer->AddVec(base, length);
		}

		dmaLength += length;
		vecOffset += length;
		transferLeft -= min_c(length, transferLeft);
	}

	// If we're writing partially, we always need to have a block sized bounce
	// buffer (or else we would overwrite memory to be written on the read in
	// the first phase).
	if (request->IsWrite()) {
		generic_size_t diff = dmaLength & (fBlockSize - 1);

		// If the transfer length is block aligned and we're writing past the
		// end of the given data, we still have to check the whether the last
		// vec is a bounce buffer segment shorter than the block size. If so, we
		// have to cut back the complete block and use a bounce buffer for it
		// entirely.
		if (diff == 0 && offset + (off_t)dmaLength > requestEnd) {
			const generic_io_vec& dmaVec
				= dmaBuffer->VecAt(dmaBuffer->VecCount() - 1);
			ASSERT(dmaVec.base >= dmaBuffer->PhysicalBounceBufferAddress()
				&& dmaVec.base
					< dmaBuffer->PhysicalBounceBufferAddress()
						+ fBounceBufferSize);
				// We can be certain that the last vec is a bounce buffer vec,
				// since otherwise the DMA buffer couldn't exceed the end of the
				// request data.
			if (dmaVec.length < fBlockSize)
				diff = fBlockSize;
		}

		if (diff != 0) {
			// Not yet block aligned -- cut back to the previous block and add
			// a block-sized bounce buffer segment.
			TRACE("  partial end write: %lu, diff %lu\n", dmaLength, diff);

			_CutBuffer(*dmaBuffer, physicalBounceBuffer, bounceLeft, diff);
			dmaLength -= diff;

			if (_AddBounceBuffer(*dmaBuffer, physicalBounceBuffer,
					bounceLeft, fBlockSize, true) == 0) {
				// If we cannot write anything, we can't process the request at
				// all.
				TRACE("  adding bounce buffer failed!!!\n");
				if (dmaLength == 0)
					return B_BAD_VALUE;
			} else
				dmaLength += fBlockSize;
		}
	}

	// If total length not block aligned, use bounce buffer for padding (read
	// case only).
	while ((dmaLength & (fBlockSize - 1)) != 0) {
		TRACE("  dmaLength not block aligned: %lu\n", dmaLength);
		generic_size_t length
			= (dmaLength + fBlockSize - 1) & ~(fBlockSize - 1);

		// If total length > max transfer size, segment count > max segment
		// count, truncate.
		// TODO: sometimes we can replace the last vec with the bounce buffer
		// to let it match the restrictions.
		if (length > fRestrictions.max_transfer_size
			|| dmaBuffer->VecCount() == fRestrictions.max_segment_count
			|| bounceLeft < length - dmaLength) {
			// cut the part of dma length
			TRACE("  can't align length due to max transfer size, segment "
				"count restrictions, or lacking bounce buffer space\n");
			generic_size_t toCut = dmaLength
				& (max_c(fBlockSize, fRestrictions.alignment) - 1);
			dmaLength -= toCut;
			if (dmaLength == 0) {
				// No whole block fits the direct vector list. A short
				// read can still use one bounce vector for the enclosing
				// block. Finish() copies only the requested bytes.
				dmaBuffer->SetVecCount(0);
				generic_addr_t base = dmaBuffer->PhysicalBounceBufferAddress();
				const generic_size_t mask = fBlockSize - 1;
				// The aligned budget above bounds this sum including padding.
				generic_size_t padded = (partialBegin + totalLength + mask) & ~mask;
				dmaLength = min_c(padded, fBounceBufferSize);
				_RestrictBoundaryAndSegmentSize(base, dmaLength);
				dmaLength &= ~(fBlockSize - 1);
				if (dmaLength == 0)
					return B_BAD_VALUE;
				dmaBuffer->AddVec(base, dmaLength);

				physicalBounceBuffer = base + dmaLength;
				bounceLeft = fBounceBufferSize - dmaLength;
			} else {
				_CutBuffer(*dmaBuffer, physicalBounceBuffer, bounceLeft, toCut);
			}
		} else {
			TRACE("  adding %lu bytes final bounce buffer\n",
				length - dmaLength);
			length -= dmaLength;
			length = _AddBounceBuffer(*dmaBuffer, physicalBounceBuffer,
				bounceLeft, length, true);
			if (length == 0)
				return B_BAD_VALUE;
			dmaLength += length;
		}
	}

	// A successful translation must advance the request. In particular,
	// cutting a short map back to a block must not publish empty I/O.
	if (dmaLength <= partialBegin || (dmaLength & (fBlockSize - 1)) != 0
		|| dmaLength > budget)
		return B_BAD_VALUE;

	operation->SetBuffer(dmaBuffer);
	operation->SetBlockSize(fBlockSize);
	operation->SetOriginalRange(originalOffset,
		min_c(offset + (off_t)dmaLength, requestEnd) - originalOffset);
	operation->SetRange(offset, dmaLength);
	operation->SetPartial(partialBegin != 0,
		offset + (off_t)dmaLength > requestEnd);

	operation->SetUsesBounceBuffer(bounceLeft < fBounceBufferSize);
	if (!operation->UsesBounceBuffer())
		dmaBuffer->SetBounceBuffer(NULL);

	status_t error = operation->Prepare(request);
	if (error != B_OK) {
		// Prepare attaches the child only after all fallible copies.
		// Clear its borrowed pointers before the scheduler reuses it.
		operation->SetParent(NULL);
		operation->SetBuffer(NULL);
		operation->SetUsesBounceBuffer(false);
		dmaBuffer->SetBounceBuffer(NULL);
		return error;
	}

	fDMABuffers.RemoveHead();
	if (operation->UsesBounceBuffer())
		fBounceBuffers.RemoveHead();

	request->Advance(operation->OriginalLength());

	return B_OK;
}


void
DMAResource::RecycleBuffer(DMABuffer* buffer)
{
	if (buffer == NULL)
		return;

	MutexLocker _(fLock);
	fDMABuffers.Add(buffer);
	if (buffer->BounceBuffer() != NULL) {
		fBounceBuffers.Add(buffer->BounceBuffer());
		buffer->SetBounceBuffer(NULL);
	}
}


/*!	How many DMA buffers and bounce buffers are not in use: for the I/O
	scheduler's report when it cannot start anything.
*/
void
DMAResource::GetFreeBufferCounts(uint32& buffers, uint32& bounceBuffers)
{
	MutexLocker _(fLock);
	buffers = fDMABuffers.Count();
	bounceBuffers = fBounceBuffers.Count();
}


bool
DMAResource::_NeedsBoundsBuffers() const
{
	return fRestrictions.alignment > 1
		|| fRestrictions.low_address != 0
		|| fRestrictions.high_address != ~(generic_addr_t)0
		|| fBlockSize > 1;
}




#if 0


status_t
create_dma_resource(restrictions)
{
	// Restrictions are: transfer size, address space, alignment
	// segment min/max size, num segments
}


void
delete_dma_resource(resource)
{
}


dma_buffer_alloc(resource, size)
{
}


dma_buffer_free(buffer)
{
//	Allocates or frees memory in that DMA buffer.
}

#endif	// 0
