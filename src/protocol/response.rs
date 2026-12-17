use super::{read_f32_from_offset, read_u32_from_offset};
use crate::camera_params::{ColorCameraParams, IrCameraParams};

pub(crate) fn parse_serial(data: &[u8]) -> String {
    data.iter()
        .step_by(2)
        .take_while(|&&b| b > 0)
        .map(|&b| char::from(b))
        .collect()
}

pub(crate) fn parse_firmware(data: &[u8]) -> Option<String> {
    let record = data.as_chunks::<16>().0.get(3)?;

    let maj_min = read_u32_from_offset(record, 0)?;
    let revision = read_u32_from_offset(record, 4)?;
    let build = read_u32_from_offset(record, 8)?;
    let maj = maj_min >> 16;
    let min = maj_min & 0xffff;

    Some(format!("{maj}.{min}.{revision}.{build}"))
}

pub(crate) fn parse_status(data: &[u8]) -> Option<u32> {
    read_u32_from_offset(data, 0)
}

// TODO: replace with zerocopy
pub(crate) fn parse_color_camera_params(bytes: &[u8]) -> Option<ColorCameraParams> {
    let words = (0..25)
        .map(|i| read_f32_from_offset(bytes, 1 + i * 4))
        .collect::<Option<Vec<f32>>>()?;

    Some(ColorCameraParams {
        fx: words[0],
        fy: words[0], // repeated
        cx: words[1],
        cy: words[2],
        shift_d: words[3],
        shift_m: words[4],
        mx_x3y0: words[5],
        mx_x0y3: words[6],
        mx_x2y1: words[7],
        mx_x1y2: words[8],
        mx_x2y0: words[9],
        mx_x0y2: words[10],
        mx_x1y1: words[11],
        mx_x1y0: words[12],
        mx_x0y1: words[13],
        mx_x0y0: words[14],
        my_x3y0: words[15],
        my_x0y3: words[16],
        my_x2y1: words[17],
        my_x1y2: words[18],
        my_x2y0: words[19],
        my_x0y2: words[20],
        my_x1y1: words[21],
        my_x1y0: words[22],
        my_x0y1: words[23],
        my_x0y0: words[24],
    })
}

/// Layout from libfreenect2's DepthCameraParamsResponse (response.h:260-297):
/// fx, fy, unknown0, cx, cy, k1, k2, p1, p2, k3, then 13 unknown floats.
pub(crate) fn parse_ir_camera_params(bytes: &[u8]) -> Option<IrCameraParams> {
    let word = |i: usize| read_f32_from_offset(bytes, i * 4);

    Some(IrCameraParams {
        fx: word(0)?,
        fy: word(1)?,
        cx: word(3)?,
        cy: word(4)?,
        k1: word(5)?,
        k2: word(6)?,
        p1: word(7)?,
        p2: word(8)?,
        k3: word(9)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_serial_bytes() {
        let expected = "166506435047";

        let bytes = [
            49, 0, 54, 0, 54, 0, 53, 0, 48, 0, 54, 0, 52, 0, 51, 0, 53, 0, 48, 0, 52, 0, 55, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ];

        assert_eq!(parse_serial(&bytes), expected);
    }

    #[test]
    fn parse_serial_bytes_empty() {
        assert_eq!(parse_serial(&[]), "");
    }

    #[test]
    fn parse_firmware_bytes() {
        let expected = "4.0.3917.0";

        let bytes: [u8; 80] = [
            1, 0, 1, 0, 90, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 0: 1.1.2906.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 1: 4.0.3917.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 2: 4.0.3917.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 3: 4.0.3917.0
            1, 0, 1, 0, 90, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 4: 1.1.2906.0
        ];

        assert_eq!(parse_firmware(&bytes), Some(expected.to_string()));
    }

    #[test]
    fn parse_firmware_bytes_empty() {
        assert_eq!(parse_firmware(&[]), None);
    }

    #[test]
    fn parse_firmware_fewer_than_4_records() {
        let bytes: [u8; 48] = [
            1, 0, 1, 0, 90, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 0: 1.1.2906.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 1: 4.0.3917.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 2: 4.0.3917.0
        ];

        assert_eq!(parse_firmware(&bytes), None);
    }

    #[test]
    fn parse_firmware_uses_record_3() {
        let expected = "1.1.2906.0";

        let bytes: [u8; 64] = [
            1, 0, 1, 0, 90, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 0: 1.1.2906.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 1: 4.0.3917.0
            0, 0, 4, 0, 77, 15, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 2: 4.0.3917.0
            1, 0, 1, 0, 90, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, // record 3: 1.1.2906.0
        ];

        assert_eq!(parse_firmware(&bytes), Some(expected.to_string()));
    }

    #[test]
    fn parse_status_bytes() {
        // In decimal: [1, 38, 0, 0]
        // In u32: 9729

        let expected = 0x2601; // bit 0 set: ready

        let bytes: [u8; 4] = [0x01, 0x26, 0x00, 0x00];

        assert_eq!(parse_status(&bytes), Some(expected));
    }

    #[test]
    fn parse_status_bytes_empty() {
        assert_eq!(parse_status(&[]), None);
    }

    #[test]
    fn parse_status_fewer_than_4_bytes() {
        let bytes: [u8; 3] = [0x01, 0x26, 0x00];

        assert_eq!(parse_status(&bytes), None);
    }

    #[test]
    fn parse_status_ignores_extra_bytes() {
        let expected = 0x2601; // bit 0 set: ready

        let bytes: [u8; 5] = [0x01, 0x26, 0x00, 0x00, 0x14];

        assert_eq!(parse_status(&bytes), Some(expected));
    }

    // TODO: add unit tests for color camera params

    #[test]
    fn parse_ir_camera_params_bytes() {
        let words: [f32; 23] = [
            365.0, 366.0, 0.0, 256.5, 207.5, 0.09, -0.27, 0.001, 0.002, 0.09, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        ];
        let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();

        let params = parse_ir_camera_params(&bytes).unwrap();

        assert_eq!(params.fx, 365.0);
        assert_eq!(params.fy, 366.0);
        assert_eq!(params.cx, 256.5);
        assert_eq!(params.cy, 207.5);
        assert_eq!(params.k1, 0.09);
        assert_eq!(params.k2, -0.27);
        assert_eq!(params.p1, 0.001);
        assert_eq!(params.p2, 0.002);
        assert_eq!(params.k3, 0.09);
    }

    #[test]
    fn parse_ir_camera_params_too_short() {
        assert!(parse_ir_camera_params(&[0; 39]).is_none());
    }
}
