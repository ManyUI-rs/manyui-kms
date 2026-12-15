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
}
