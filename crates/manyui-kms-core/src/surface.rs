//! Bounded, off-screen storage for public pixels only.
//!
//! This module does not draw text, measure views or present a frame. It must
//! not be used for secrets: its memory is not zeroized and it may be copied.

/// A logical RGB colour, represented as `0x00RRGGBB`, independent of the
/// byte order and format required by a particular DRM framebuffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Color(u32);

impl Color {
    pub const fn rgb(red: u8, green: u8, blue: u8) -> Self {
        Self(((red as u32) << 16) | ((green as u32) << 8) | blue as u32)
    }

    pub const fn value(self) -> u32 {
        self.0
    }
}

/// Failure to allocate or draw; never contains screen content.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    EmptySize,
    TooLarge,
    Allocation,
    OutOfBounds,
    /// The target pitch cannot hold a complete row.
    InvalidPitch,
    /// The target buffer is too small for the declared layout.
    BufferTooSmall,
}

/// A public RGB image, never an actual display surface or a private view.
pub struct Surface {
    width: u32,
    height: u32,
    pixels: Vec<u32>,
}

impl Surface {
    /// Create a filled surface. `max_pixels` is an explicit host limit; zero
    /// dimensions, arithmetic overflow and allocation failure are refused.
    pub fn new(width: u32, height: u32, max_pixels: usize, color: Color) -> Result<Self, Error> {
        if width == 0 || height == 0 {
            return Err(Error::EmptySize);
        }
        let w = usize::try_from(width).map_err(|_| Error::TooLarge)?;
        let h = usize::try_from(height).map_err(|_| Error::TooLarge)?;
        let len = w
            .checked_mul(h)
            .filter(|len| *len <= max_pixels)
            .ok_or(Error::TooLarge)?;
        let mut pixels = Vec::new();
        pixels
            .try_reserve_exact(len)
            .map_err(|_| Error::Allocation)?;
        pixels.resize(len, color.value());
        Ok(Self {
            width,
            height,
            pixels,
        })
    }

    pub const fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// Row-major logical RGB values. The host must explicitly convert them to
    /// the target pixel format and respect its stride.
    pub fn pixels(&self) -> &[u32] {
        &self.pixels
    }

    /// Copy public pixels into an explicitly little-endian XRGB8888 buffer.
    ///
    /// Bytes for each pixel are blue, green, red, zero. Row padding and any
    /// bytes after the final pixel are left untouched. All bounds are checked
    /// before writing, so a refused layout leaves `destination` unchanged.
    /// The caller must establish the actual framebuffer format and byte order;
    /// this function neither maps a device nor presents pixels.
    pub fn copy_xrgb8888_le(&self, destination: &mut [u8], pitch: usize) -> Result<(), Error> {
        let width = usize::try_from(self.width).map_err(|_| Error::TooLarge)?;
        let height = usize::try_from(self.height).map_err(|_| Error::TooLarge)?;
        let row_bytes = width.checked_mul(4).ok_or(Error::TooLarge)?;
        if pitch < row_bytes {
            return Err(Error::InvalidPitch);
        }
        let required = (height - 1)
            .checked_mul(pitch)
            .and_then(|offset| offset.checked_add(row_bytes))
            .ok_or(Error::TooLarge)?;
        if destination.len() < required {
            return Err(Error::BufferTooSmall);
        }
        for row in 0..height {
            let source = &self.pixels[row * width..(row + 1) * width];
            let output = &mut destination[row * pitch..row * pitch + row_bytes];
            for (pixel, target) in source.iter().zip(output.as_chunks_mut::<4>().0) {
                *target = pixel.to_le_bytes();
            }
        }
        Ok(())
    }

    /// Copy one rectangle of public pixels into the same place of an
    /// explicitly little-endian XRGB8888 buffer laid out as the whole
    /// surface (`pitch` bytes per row), as [`Surface::copy_xrgb8888_le`]
    /// would write it: only the damaged part of a back buffer is renewed.
    ///
    /// The rectangle must lie within the surface, and the buffer hold its
    /// last row; every bound is checked before writing, so a refused call
    /// leaves `destination` unchanged. Pixels outside the rectangle, row
    /// padding included, are left untouched; a zero-area rectangle is a
    /// no-op.
    pub fn copy_rect_xrgb8888_le(
        &self,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
        destination: &mut [u8],
        pitch: usize,
    ) -> Result<(), Error> {
        let right = x
            .checked_add(width)
            .filter(|right| *right <= self.width)
            .ok_or(Error::OutOfBounds)?;
        let bottom = y
            .checked_add(height)
            .filter(|bottom| *bottom <= self.height)
            .ok_or(Error::OutOfBounds)?;
        let stride = usize::try_from(self.width).map_err(|_| Error::TooLarge)?;
        let row_bytes = stride.checked_mul(4).ok_or(Error::TooLarge)?;
        if pitch < row_bytes {
            return Err(Error::InvalidPitch);
        }
        if width == 0 || height == 0 {
            return Ok(());
        }
        let (left, top) = (x as usize, y as usize);
        let (right, bottom) = (right as usize, bottom as usize);
        let required = (bottom - 1)
            .checked_mul(pitch)
            .and_then(|offset| offset.checked_add(right * 4))
            .ok_or(Error::TooLarge)?;
        if destination.len() < required {
            return Err(Error::BufferTooSmall);
        }
        for row in top..bottom {
            let source = &self.pixels[row * stride + left..row * stride + right];
            let output = &mut destination[row * pitch + left * 4..row * pitch + right * 4];
            for (pixel, target) in source.iter().zip(output.as_chunks_mut::<4>().0) {
                *target = pixel.to_le_bytes();
            }
        }
        Ok(())
    }

    /// Fill a rectangle only when all of it lies within the surface. Invalid
    /// rectangles leave the surface unchanged; zero-area rectangles are no-ops.
    pub fn fill_rect(
        &mut self,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
        color: Color,
    ) -> Result<(), Error> {
        let right = x
            .checked_add(width)
            .filter(|right| *right <= self.width)
            .ok_or(Error::OutOfBounds)?;
        let bottom = y
            .checked_add(height)
            .filter(|bottom| *bottom <= self.height)
            .ok_or(Error::OutOfBounds)?;
        let stride = self.width as usize;
        for row in y..bottom {
            let start = row as usize * stride + x as usize;
            let end = row as usize * stride + right as usize;
            self.pixels[start..end].fill(color.value());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fills_only_the_requested_rectangle() {
        let mut surface = Surface::new(4, 3, 12, Color::rgb(0, 0, 0)).unwrap();
        let red = Color::rgb(255, 0, 0);
        surface.fill_rect(1, 1, 2, 1, red).unwrap();
        assert_eq!(surface.size(), (4, 3));
        assert_eq!(
            surface.pixels(),
            &[0, 0, 0, 0, 0, red.value(), red.value(), 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn rejects_invalid_bounds_without_modification() {
        let mut surface = Surface::new(2, 2, 4, Color::rgb(1, 2, 3)).unwrap();
        let before = surface.pixels().to_vec();
        assert_eq!(
            surface.fill_rect(1, 1, 2, 1, Color::rgb(0, 0, 0)),
            Err(Error::OutOfBounds)
        );
        assert_eq!(
            surface.fill_rect(u32::MAX, 0, 1, 1, Color::rgb(0, 0, 0)),
            Err(Error::OutOfBounds)
        );
        assert_eq!(surface.pixels(), before);
    }

    #[test]
    fn refuses_empty_or_excessive_allocations() {
        assert!(matches!(
            Surface::new(0, 1, 100, Color::rgb(0, 0, 0)),
            Err(Error::EmptySize)
        ));
        assert!(matches!(
            Surface::new(u32::MAX, u32::MAX, 100, Color::rgb(0, 0, 0)),
            Err(Error::TooLarge)
        ));
        assert!(matches!(
            Surface::new(4, 3, 11, Color::rgb(0, 0, 0)),
            Err(Error::TooLarge)
        ));
    }

    #[test]
    fn exports_little_endian_pixels_without_touching_padding() {
        let mut surface = Surface::new(2, 2, 4, Color::rgb(0x12, 0x34, 0x56)).unwrap();
        surface
            .fill_rect(1, 1, 1, 1, Color::rgb(0xa1, 0xb2, 0xc3))
            .unwrap();
        let mut output = [0xee; 20];
        surface.copy_xrgb8888_le(&mut output, 12).unwrap();
        assert_eq!(
            output,
            [
                0x56, 0x34, 0x12, 0, 0x56, 0x34, 0x12, 0, 0xee, 0xee, 0xee, 0xee, 0x56, 0x34, 0x12,
                0, 0xc3, 0xb2, 0xa1, 0
            ]
        );
    }

    #[test]
    fn refuses_bad_pitch_short_buffer_and_overflow_without_writing() {
        let surface = Surface::new(2, 2, 4, Color::rgb(1, 2, 3)).unwrap();
        let mut output = [0xee; 20];
        assert_eq!(
            surface.copy_xrgb8888_le(&mut output, 7),
            Err(Error::InvalidPitch)
        );
        assert_eq!(
            surface.copy_xrgb8888_le(&mut output[..19], 12),
            Err(Error::BufferTooSmall)
        );
        assert_eq!(
            surface.copy_xrgb8888_le(&mut output, usize::MAX),
            Err(Error::TooLarge)
        );
        assert_eq!(output, [0xee; 20]);
    }

    #[test]
    fn copies_only_the_rectangle_in_place() {
        let mut surface = Surface::new(3, 2, 6, Color::rgb(0x12, 0x34, 0x56)).unwrap();
        surface
            .fill_rect(1, 1, 2, 1, Color::rgb(0xa1, 0xb2, 0xc3))
            .unwrap();
        // Pitch 16: one padding pixel per row, never written.
        let mut output = [0xee; 32];
        surface
            .copy_rect_xrgb8888_le(1, 1, 2, 1, &mut output, 16)
            .unwrap();
        let mut expected = [0xee; 32];
        expected[20..28].copy_from_slice(&[0xc3, 0xb2, 0xa1, 0, 0xc3, 0xb2, 0xa1, 0]);
        assert_eq!(output, expected);
        // The whole surface by rectangles is the whole copy.
        let mut whole = [0xee; 32];
        surface.copy_xrgb8888_le(&mut whole, 16).unwrap();
        let mut pieces = [0xee; 32];
        surface
            .copy_rect_xrgb8888_le(0, 0, 3, 1, &mut pieces, 16)
            .unwrap();
        surface
            .copy_rect_xrgb8888_le(0, 1, 3, 1, &mut pieces, 16)
            .unwrap();
        assert_eq!(pieces, whole);
    }

    #[test]
    fn refuses_a_rectangle_out_of_bounds_or_a_short_buffer_without_writing() {
        let surface = Surface::new(3, 2, 6, Color::rgb(1, 2, 3)).unwrap();
        let mut output = [0xee; 32];
        assert_eq!(
            surface.copy_rect_xrgb8888_le(2, 0, 2, 1, &mut output, 16),
            Err(Error::OutOfBounds)
        );
        assert_eq!(
            surface.copy_rect_xrgb8888_le(0, u32::MAX, 1, 2, &mut output, 16),
            Err(Error::OutOfBounds)
        );
        assert_eq!(
            surface.copy_rect_xrgb8888_le(0, 0, 1, 1, &mut output, 11),
            Err(Error::InvalidPitch)
        );
        // The last row needs 16 + 12 bytes.
        assert_eq!(
            surface.copy_rect_xrgb8888_le(0, 1, 3, 1, &mut output[..27], 16),
            Err(Error::BufferTooSmall)
        );
        assert_eq!(
            surface.copy_rect_xrgb8888_le(0, 0, 1, 2, &mut output, usize::MAX),
            Err(Error::TooLarge)
        );
        assert_eq!(output, [0xee; 32]);
        // Zero area: nothing to do, even with an empty buffer.
        assert_eq!(
            surface.copy_rect_xrgb8888_le(1, 1, 0, 1, &mut [], 12),
            Ok(())
        );
    }
}
