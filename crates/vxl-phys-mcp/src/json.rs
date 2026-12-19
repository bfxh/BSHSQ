//! 最小完备 JSON 值 / 解析器 / 序列化器（零外部依赖）。
//!
//! 只服务 MCP/JSON-RPC：保留对象键输入序、严格数字语法、拒绝尾部垃圾、限制嵌套深度。

use std::fmt;

/// JSON 值。对象用 `Vec<(String, Json)>` 保序，便于确定性输出与测试对拍。
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    /// 原始 JSON 数字字面量（保留客户端 `id` 等大整数的精确回显；不引入双精度类型）。
    Num(String),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

/// JSON 解析错误（带字节位置）。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JsonError {
    pub message: String,
    pub position: usize,
}

impl fmt::Display for JsonError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} at byte {}", self.message, self.position)
    }
}

impl std::error::Error for JsonError {}

impl Json {
    /// 从 JSON 文本解析。
    pub fn parse(text: &str) -> Result<Self, JsonError> {
        let mut parser = Parser {
            bytes: text.as_bytes(),
            pos: 0,
            depth: 0,
        };
        let value = parser.value()?;
        parser.ws();
        if parser.pos != parser.bytes.len() {
            return Err(parser.err("trailing characters"));
        }
        Ok(value)
    }

    /// 序列化为紧凑 JSON。
    pub fn stringify(&self) -> String {
        let mut out = String::new();
        self.write_to(&mut out);
        out
    }

    /// 对象取键（非对象返回 `None`）。
    pub fn get(&self, key: &str) -> Option<&Json> {
        self.as_object()?
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v)
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_f32(&self) -> Option<f32> {
        match self {
            Self::Num(s) => s.parse::<f32>().ok().filter(|n| n.is_finite()),
            _ => None,
        }
    }

    pub fn as_u64(&self) -> Option<u64> {
        let Self::Num(s) = self else {
            return None;
        };
        if let Ok(v) = s.parse::<u64>() {
            return Some(v);
        }
        let n = s.parse::<f32>().ok()?;
        if !n.is_finite() || n < 0.0 || n.fract() != 0.0 || n > 16_777_216.0 {
            return None;
        }
        Some(n as u64)
    }

    pub fn as_array(&self) -> Option<&[Json]> {
        match self {
            Self::Arr(items) => Some(items),
            _ => None,
        }
    }

    pub fn as_object(&self) -> Option<&[(String, Json)]> {
        match self {
            Self::Obj(items) => Some(items),
            _ => None,
        }
    }

    pub fn is_null(&self) -> bool {
        matches!(self, Self::Null)
    }

    /// 构造对象（调用处保持键顺序）。
    pub fn object(items: Vec<(&str, Json)>) -> Self {
        Self::Obj(items.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }

    fn write_to(&self, out: &mut String) {
        match self {
            Self::Null => out.push_str("null"),
            Self::Bool(true) => out.push_str("true"),
            Self::Bool(false) => out.push_str("false"),
            Self::Num(s) => out.push_str(s),
            Self::Str(s) => write_escaped(s, out),
            Self::Arr(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    item.write_to(out);
                }
                out.push(']');
            }
            Self::Obj(items) => {
                out.push('{');
                for (i, (key, value)) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_escaped(key, out);
                    out.push(':');
                    value.write_to(out);
                }
                out.push('}');
            }
        }
    }
}

impl Json {
    pub fn obj_empty() -> Self {
        Self::Obj(Vec::new())
    }

    /// 由 f32 构造数字（非有限值降级为 `null`，保证永远输出合法 JSON）。
    pub fn num(n: f32) -> Self {
        if !n.is_finite() {
            return Self::Null;
        }
        if n == 0.0 {
            return Self::Num("0".into());
        }
        Self::Num(format!("{n}"))
    }

    /// 由无符号整数构造数字（精确十进制文本，不经浮点）。
    pub fn uint(n: u64) -> Self {
        Self::Num(n.to_string())
    }

    /// 由有符号整数构造数字（精确十进制文本，不经浮点）。
    pub fn int(n: i64) -> Self {
        Self::Num(n.to_string())
    }

    pub fn boolean(b: bool) -> Self {
        Self::Bool(b)
    }

    pub fn text(s: impl Into<String>) -> Self {
        Self::Str(s.into())
    }

    pub fn array(items: Vec<Json>) -> Self {
        Self::Arr(items)
    }
}

fn write_escaped(s: &str, out: &mut String) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn err(&self, message: &str) -> JsonError {
        JsonError {
            message: message.to_string(),
            position: self.pos,
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn bump(&mut self) -> Option<u8> {
        let b = self.peek()?;
        self.pos += 1;
        Some(b)
    }

    fn ws(&mut self) {
        while matches!(self.peek(), Some(b' ' | b'\t' | b'\r' | b'\n')) {
            self.pos += 1;
        }
    }

    fn expect_word(&mut self, word: &str) -> Result<(), JsonError> {
        let tail = &self.bytes[self.pos..];
        if tail.starts_with(word.as_bytes()) {
            self.pos += word.len();
            Ok(())
        } else {
            Err(self.err("invalid literal"))
        }
    }

    fn value(&mut self) -> Result<Json, JsonError> {
        self.ws();
        let Some(b) = self.peek() else {
            return Err(self.err("unexpected end of input"));
        };
        match b {
            b'n' => {
                self.expect_word("null")?;
                Ok(Json::Null)
            }
            b't' => {
                self.expect_word("true")?;
                Ok(Json::Bool(true))
            }
            b'f' => {
                self.expect_word("false")?;
                Ok(Json::Bool(false))
            }
            b'"' => Ok(Json::Str(self.string()?)),
            b'[' => self.array(),
            b'{' => self.object(),
            b'-' | b'0'..=b'9' => self.number(),
            _ => Err(self.err("unexpected character")),
        }
    }

    fn array(&mut self) -> Result<Json, JsonError> {
        self.enter()?;
        self.pos += 1;
        let mut items = Vec::new();
        self.ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Arr(items));
        }
        loop {
            items.push(self.value()?);
            self.ws();
            match self.bump() {
                Some(b',') => continue,
                Some(b']') => break,
                _ => return Err(self.err("expected ',' or ']'")),
            }
        }
        self.depth -= 1;
        Ok(Json::Arr(items))
    }

    fn object(&mut self) -> Result<Json, JsonError> {
        self.enter()?;
        self.pos += 1;
        let mut items = Vec::new();
        self.ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Obj(items));
        }
        loop {
            self.ws();
            if self.peek() != Some(b'"') {
                return Err(self.err("expected object key"));
            }
            let key = self.string()?;
            self.ws();
            if self.bump() != Some(b':') {
                return Err(self.err("expected ':'"));
            }
            let value = self.value()?;
            items.push((key, value));
            self.ws();
            match self.bump() {
                Some(b',') => continue,
                Some(b'}') => break,
                _ => return Err(self.err("expected ',' or '}'")),
            }
        }
        self.depth -= 1;
        Ok(Json::Obj(items))
    }

    fn enter(&mut self) -> Result<(), JsonError> {
        self.depth += 1;
        if self.depth > 128 {
            return Err(self.err("nesting too deep"));
        }
        Ok(())
    }

    fn string(&mut self) -> Result<String, JsonError> {
        self.pos += 1;
        let mut out = String::new();
        loop {
            let Some(b) = self.bump() else {
                return Err(self.err("unterminated string"));
            };
            match b {
                b'"' => return Ok(out),
                b'\\' => self.escape(&mut out)?,
                0x00..=0x1f => return Err(self.err("control character in string")),
                0x20..=0x7f => out.push(b as char),
                _ => {
                    let start = self.pos - 1;
                    let width = utf8_width(b).ok_or_else(|| self.err("invalid UTF-8"))?;
                    if start + width > self.bytes.len() {
                        return Err(self.err("invalid UTF-8"));
                    }
                    let chunk = std::str::from_utf8(&self.bytes[start..start + width])
                        .map_err(|_| self.err("invalid UTF-8"))?;
                    out.push_str(chunk);
                    self.pos = start + width;
                }
            }
        }
    }

    fn escape(&mut self, out: &mut String) -> Result<(), JsonError> {
        let Some(esc) = self.bump() else {
            return Err(self.err("unterminated escape"));
        };
        match esc {
            b'"' => out.push('"'),
            b'\\' => out.push('\\'),
            b'/' => out.push('/'),
            b'b' => out.push('\u{08}'),
            b'f' => out.push('\u{0c}'),
            b'n' => out.push('\n'),
            b'r' => out.push('\r'),
            b't' => out.push('\t'),
            b'u' => return self.unicode_escape(out),
            _ => return Err(self.err("invalid escape")),
        }
        Ok(())
    }

    fn unicode_escape(&mut self, out: &mut String) -> Result<(), JsonError> {
        let first = self.hex4()?;
        let code = match first {
            0xd800..=0xdbff => {
                self.expect_low_marker()?;
                let second = self.hex4()?;
                if !(0xdc00..=0xdfff).contains(&second) {
                    return Err(self.err("invalid low surrogate"));
                }
                0x10000 + ((first - 0xd800) << 10) + (second - 0xdc00)
            }
            0xdc00..=0xdfff => return Err(self.err("unexpected low surrogate")),
            _ => first,
        };
        let ch = char::from_u32(code).ok_or_else(|| self.err("invalid code point"))?;
        out.push(ch);
        Ok(())
    }

    fn expect_low_marker(&mut self) -> Result<(), JsonError> {
        if self.bump() == Some(b'\\') && self.bump() == Some(b'u') {
            return Ok(());
        }
        Err(self.err("missing low surrogate"))
    }

    fn hex4(&mut self) -> Result<u32, JsonError> {
        let mut value = 0u32;
        for _ in 0..4 {
            let Some(b) = self.bump() else {
                return Err(self.err("short unicode escape"));
            };
            let digit = match b {
                b'0'..=b'9' => (b - b'0') as u32,
                b'a'..=b'f' => (b - b'a' + 10) as u32,
                b'A'..=b'F' => (b - b'A' + 10) as u32,
                _ => return Err(self.err("invalid hex digit")),
            };
            value = (value << 4) | digit;
        }
        Ok(value)
    }

    fn digits(&mut self) {
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.pos += 1;
        }
    }

    fn require_digit(&self, message: &str) -> Result<(), JsonError> {
        if matches!(self.peek(), Some(b'0'..=b'9')) {
            Ok(())
        } else {
            Err(self.err(message))
        }
    }

    fn number(&mut self) -> Result<Json, JsonError> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        match self.peek() {
            Some(b'0') => {
                self.pos += 1;
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.err("leading zero in number"));
                }
            }
            Some(b'1'..=b'9') => self.digits(),
            _ => return Err(self.err("invalid number")),
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            self.require_digit("missing fraction digits")?;
            self.digits();
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            self.require_digit("missing exponent digits")?;
            self.digits();
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos])
            .map_err(|_| self.err("invalid number"))?;
        let value: f32 = text.parse().map_err(|_| self.err("invalid number"))?;
        if !value.is_finite() {
            return Err(self.err("number out of range"));
        }
        Ok(Json::Num(text.to_string()))
    }
}

fn utf8_width(first: u8) -> Option<usize> {
    match first {
        0xc2..=0xdf => Some(2),
        0xe0..=0xef => Some(3),
        0xf0..=0xf4 => Some(4),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::{Json, JsonError};

    #[test]
    fn parses_nested_and_unicode() -> Result<(), JsonError> {
        let value = Json::parse(r#"{"a":[1,-2.5e2,true,null,"x\n\u4e2d\ud83d\ude00"]}"#)?;
        let arr = value
            .get("a")
            .and_then(Json::as_array)
            .ok_or_else(|| JsonError {
                message: "missing".into(),
                position: 0,
            })?;
        assert_eq!(arr.len(), 5);
        assert_eq!(arr[1].as_f32(), Some(-250.0));
        assert_eq!(arr[4].as_str(), Some("x\n中😀"));
        assert_eq!(Json::parse(&value.stringify())?, value);
        Ok(())
    }

    #[test]
    fn rejects_bad_json() {
        for text in ["", "[1,]", "{\"a\":}", "01", "\"\\ud800\"", "1 2", "1e999"] {
            assert!(Json::parse(text).is_err(), "should reject {text:?}");
        }
    }

    #[test]
    fn integer_and_zero_serialization() -> Result<(), JsonError> {
        assert_eq!(Json::num(1.0).stringify(), "1");
        assert_eq!(Json::num(-0.0).stringify(), "0");
        assert_eq!(Json::num(1.5).stringify(), "1.5");
        assert_eq!(Json::uint(9007199254740993).stringify(), "9007199254740993");
        let big = Json::parse("1234567890123456789")?;
        assert_eq!(big.stringify(), "1234567890123456789");
        assert_eq!(Json::num(f32::NAN).stringify(), "null");
        Ok(())
    }
}
