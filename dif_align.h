/*
* dif_align.h -- DIF frame alignment for raw iso DVCPRO50 / DVCPRO HD capture
* Copyright (C) 2026 computerequipmentgroup
*
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation; either version 2 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program; if not, write to the Free Software Foundation,
* Inc., 59 Temple Place - Suite 330, Boston, MA 02111-1307, USA.
*/

#ifndef _DIF_ALIGN_H
#define _DIF_ALIGN_H 1

/// One DIF block (IEC 61834, SMPTE 314M, SMPTE 370M)
#define DIF_BLOCK_SIZE      80
/// One DIF sequence: 1 header, 2 subcode, 3 VAUX, 9 audio, 135 video blocks
#define DIF_SEQUENCE_SIZE   12000

/// Payload of a raw iso packet, if it carries DV (CIP FMT 0) data.
/// Returns the payload length (0 for empty or non-DV packets) and points
/// *payload at the DIF data following the 8-byte CIP header.
int DifCipPayload( const unsigned char *data, unsigned int len,
	const unsigned char **payload );

/// Section type (SCT) of a DIF block: 0 header, 1 subcode, 2 VAUX,
/// 3 audio, 4 video.
inline int DifSct( const unsigned char *block )
{
	return ( block[ 0 ] >> 5 ) & 7;
}

/// DIF sequence number (DSEQ) of a DIF block.
inline int DifDseq( const unsigned char *block )
{
	return ( block[ 1 ] >> 4 ) & 0x0F;
}

/// Channel a DIF block belongs to, from FSC (byte 1 bit 3) and FSP
/// (byte 1 bit 2).  SMPTE 370M (DVCPRO HD, 4 channels): FSC=0/FSP=1 is
/// channel 0, FSC=1/FSP=1 channel 1, FSC=0/FSP=0 channel 2, FSC=1/FSP=0
/// channel 3 (for 720p channels 0+1 carry frame A, 2+3 frame B).  With
/// 1 or 2 channels (DV25, SMPTE 314M DVCPRO50) FSP is reserved and only
/// FSC counts.
inline int DifChannel( const unsigned char *block, int channels )
{
	int fsc = ( block[ 1 ] >> 3 ) & 1;
	int fsp = ( block[ 1 ] >> 2 ) & 1;
	if ( channels >= 4 )
		return fsc + 2 * ( 1 - fsp );
	return fsc;
}

/// True if this DIF block is the first block of a DIF frame: the header
/// block (SCT 0) of DIF sequence 0 of channel 0.
inline bool DifIsFrameStart( const unsigned char *block, int channels )
{
	return DifSct( block ) == 0 && DifDseq( block ) == 0 &&
		DifChannel( block, channels ) == 0;
}

/** Reassembles whole DIF frames from a stream of raw iso packet payloads.

    Every DIF frame starts with the header block of DIF sequence 0 of
    channel 0.  The aligner locks onto that block and then checks each
    frame before handing it out: every DIF sequence header must sit where
    the frame layout puts it (channels one after another, each with DSEQ
    0..N-1) and the next frame must start exactly one frame size later.
    A frame that fails the check (a lost or short packet) is dropped and
    the aligner searches for the next frame start, so the stream recovers
    with the next whole frame.
*/
class DifFrameAligner
{
public:
	DifFrameAligner();
	~DifFrameAligner();

	/// Set the frame size (bytes) and number of DIF channels (1, 2 or 4)
	/// and allocate the buffer.  Returns false on a bad geometry.
	bool Init( int frameSize, int channels );
	void Free();
	/// Forget all buffered data and the current lock (counters are kept).
	void Reset();

	/// Append one packet payload.  Only whole DIF blocks are kept; a short
	/// packet's partial block is discarded (the frame check catches the gap).
	void Append( const unsigned char *data, int len );

	/// The next verified frame (GetFrameSize() bytes, writable until
	/// ConsumeFrame()), or NULL if more data is needed.
	unsigned char *GetFrame();
	void ConsumeFrame();

	/// Frames dropped because of a broken stream since the last call.
	int TakeDroppedFrames();

	int GetFrameSize() const
	{
		return m_frameSize;
	}
	int GetChannels() const
	{
		return m_channels;
	}
	bool IsLocked() const
	{
		return m_locked;
	}
	/// Times the lock was acquired (the first lock included).
	int GetLocks() const
	{
		return m_locks;
	}
	/// Times a frame failed the continuity check while locked.
	int GetResyncs() const
	{
		return m_resyncs;
	}
	/// Scratch area of GetFrameSize() bytes, not used by the aligner.
	unsigned char *GetScratch()
	{
		return m_scratch;
	}

private:
	// not copyable (owns its buffer)
	DifFrameAligner( const DifFrameAligner & );
	DifFrameAligner &operator=( const DifFrameAligner & );

	bool Sync();
	bool CheckFrame() const;
	void Discard( int bytes );

	unsigned char *m_buf;
	unsigned char *m_scratch;
	int m_capacity;
	int m_fill;
	int m_frameSize;
	int m_channels;
	int m_seqPerChannel;
	int m_sequences;

	/// m_buf starts at a frame start candidate
	bool m_aligned;
	/// the last frame passed the check: the stream is continuous
	bool m_locked;
	/// lock lost; counting discarded bytes until it is found again
	bool m_resyncing;
	int m_discarded;
	int m_dropped;
	int m_locks;
	int m_resyncs;
};

/// Reorder the four DVCPRO HD channels of a frame into channel order 0..3
/// (each channel is identified by the FSC/FSP bits of its first header)
/// and normalise every header block: FSC/FSP/reserved bits per channel
/// slot and APT set to apt.  scratch must hold frameSize bytes.
void DifNormalizeHdFrame( unsigned char *frame, int frameSize, int apt,
	unsigned char *scratch );

/// Set APT in every header block of a frame.
void DifFixApt( unsigned char *frame, int frameSize, int apt );

#endif
