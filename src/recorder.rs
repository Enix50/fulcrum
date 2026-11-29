//! StateRecorder — аналог JPH StateRecorder: потоковая (де)сериализация
//! состояния для реплеев и rollback-сейвстейтов (Фаза 8).
//! Строгое чтение: нехватка данных — ошибка, не UB. Целые — little-endian,
//! порядок полей фиксируется вручную: сериализация участвует в детерминизме.

use crate::prim::Q64;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StateError {
    /// Запросили больше, чем осталось (порча/несовместимость стрима).
    OutOfData { needed: usize, remaining: usize },
    /// Некорректный тег в потоке (порча/несовместимость версии).
    InvalidTag(u8),
    /// Зарезервированное значение `BodyId` (== `INVALID`).
    InvalidBodyId(u32),
    /// Сохранённый id не соответствует номеру/поколению слота.
    BodyIdMismatch { slot: u32, expected: u32, got: u32 },
    /// `motion_type` и наличие `motion` не согласованы.
    InvalidBodyState { slot: u32 },
    /// Статическая конфигурация сцены не совпадает со снимком.
    SceneMismatch { slot: u32, field: &'static str },
    /// Некорректное число слотов или ссылка в freelist.
    InvalidFreelist { slot: u32, slots: u32 },
}

impl core::fmt::Display for StateError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            StateError::OutOfData { needed, remaining } => {
                write!(f, "StateRecorder: нужно {needed} байт, осталось {remaining}")
            }
            StateError::InvalidTag(tag) => {
                write!(f, "StateRecorder: неизвестный тег {tag}")
            }
            StateError::InvalidBodyId(raw) => {
                write!(f, "StateRecorder: зарезервированный BodyId {raw:#010x}")
            }
            StateError::BodyIdMismatch { slot, expected, got } => {
                write!(f, "StateRecorder: слот {slot}: ожидался id {expected:#010x}, получен {got:#010x}")
            }
            StateError::InvalidBodyState { slot } => {
                write!(f, "StateRecorder: слот {slot}: motion_type не согласован с motion")
            }
            StateError::SceneMismatch { slot, field } => {
                write!(f, "StateRecorder: слот {slot}: сцена не совпадает по полю {field}")
            }
            StateError::InvalidFreelist { slot, slots } => {
                write!(f, "StateRecorder: некорректный freelist: слот {slot} при {slots} слотах")
            }
        }
    }
}

impl std::error::Error for StateError {}

pub struct StateRecorder {
    buffer: Vec<u8>,
    read_pos: usize,
}

impl StateRecorder {
    pub fn new() -> Self {
        Self { buffer: Vec::new(), read_pos: 0 }
    }

    pub fn with_capacity(cap: usize) -> Self {
        Self { buffer: Vec::with_capacity(cap), read_pos: 0 }
    }

    /// Записанные данные (write-режим).
    pub fn bytes(&self) -> &[u8] {
        &self.buffer
    }

    pub fn remaining(&self) -> usize {
        self.buffer.len() - self.read_pos
    }

    pub fn is_eof(&self) -> bool {
        self.remaining() == 0
    }

    pub fn write_bytes(&mut self, bytes: &[u8]) {
        self.buffer.extend_from_slice(bytes);
    }

    pub fn write_i64(&mut self, v: i64) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_u32(&mut self, v: u32) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_u8(&mut self, v: u8) {
        self.buffer.push(v);
    }

    pub fn write_bool(&mut self, v: bool) {
        self.buffer.push(v as u8);
    }

    pub fn read_bytes_into(&mut self, out: &mut [u8]) -> Result<(), StateError> {
        let needed = out.len();
        if self.remaining() < needed {
            return Err(StateError::OutOfData { needed, remaining: self.remaining() });
        }
        out.copy_from_slice(&self.buffer[self.read_pos..self.read_pos + needed]);
        self.read_pos += needed;
        Ok(())
    }

    pub fn read_i64(&mut self) -> Result<i64, StateError> {
        let mut b = [0u8; 8];
        self.read_bytes_into(&mut b)?;
        Ok(i64::from_le_bytes(b))
    }

    pub fn read_u32(&mut self) -> Result<u32, StateError> {
        let mut b = [0u8; 4];
        self.read_bytes_into(&mut b)?;
        Ok(u32::from_le_bytes(b))
    }

    /// Прочитать следующее u32, не сдвигая позицию чтения. Нужно для
    /// обратно совместимых секций: старый снимок продолжается другим полем.
    pub fn peek_u32(&self) -> Result<u32, StateError> {
        let needed = 4;
        if self.remaining() < needed {
            return Err(StateError::OutOfData { needed, remaining: self.remaining() });
        }
        let mut b = [0u8; 4];
        b.copy_from_slice(&self.buffer[self.read_pos..self.read_pos + needed]);
        Ok(u32::from_le_bytes(b))
    }

    pub fn read_u8(&mut self) -> Result<u8, StateError> {
        let mut b = [0u8; 1];
        self.read_bytes_into(&mut b)?;
        Ok(b[0])
    }

    pub fn read_bool(&mut self) -> Result<bool, StateError> {
        let mut b = [0u8; 1];
        self.read_bytes_into(&mut b)?;
        Ok(b[0] != 0)
    }
}

impl Default for StateRecorder {
    fn default() -> Self {
        Self::new()
    }
}

/// Тип, восстанавливаемый из стрима. Аналог пар JPH StreamOut/StreamIn.
/// Порядок полей задаётся вручную в каждой реализации — это часть детерминизма.
pub trait SaveState {
    fn save_state(&self, recorder: &mut StateRecorder);
    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError>;
}

impl SaveState for u64 {
    fn save_state(&self, recorder: &mut StateRecorder) {
        recorder.write_i64(*self as i64);
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        *self = recorder.read_i64()? as u64;
        Ok(())
    }
}

impl<const F: u8> SaveState for Q64<F> {
    fn save_state(&self, recorder: &mut StateRecorder) {
        recorder.write_i64(self.raw());
    }

    fn restore_state(&mut self, recorder: &mut StateRecorder) -> Result<(), StateError> {
        *self = Q64::from_raw(recorder.read_i64()?);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prim::Fixed;

    #[test]
    fn roundtrip() {
        let mut r = StateRecorder::new();
        let v = Fixed::from_f64(123.456);
        v.save_state(&mut r);
        r.write_u32(0xDEAD_BEEF);
        r.write_bool(true);

        let mut r2 = StateRecorder { buffer: r.bytes().to_vec(), read_pos: 0 };
        let mut v2 = Fixed::ZERO;
        v2.restore_state(&mut r2).unwrap();
        assert_eq!(v, v2);
        assert_eq!(r2.read_u32().unwrap(), 0xDEAD_BEEF);
        assert!(r2.read_bool().unwrap());
        assert!(r2.is_eof());
    }

    #[test]
    fn out_of_data_is_error_not_ub() {
        let mut r = StateRecorder::new();
        r.write_u32(1);
        let mut r2 = StateRecorder { buffer: r.bytes().to_vec(), read_pos: 0 };
        assert!(matches!(
            r2.read_i64(),
            Err(StateError::OutOfData { needed: 8, remaining: 4 })
        ));
    }
}
