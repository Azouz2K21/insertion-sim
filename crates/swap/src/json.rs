//! A small JSON reader for the live commands on stdin.

/// A parsed JSON value; objects keep their key order.
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    /// Field of an object.
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Obj(fields) => fields.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
}

/// Parse one JSON document.
pub fn parse(s: &str) -> Result<Json, String> {
    let mut p = Parser {
        b: s.as_bytes(),
        i: 0,
    };
    let v = p.value()?;
    p.ws();
    if p.i != p.b.len() {
        return Err(format!("unexpected text at {}", p.i));
    }
    Ok(v)
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.b.get(self.i).is_some_and(|c| c.is_ascii_whitespace()) {
            self.i += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.ws();
        self.b.get(self.i).copied()
    }

    fn expect(&mut self, c: u8) -> Result<(), String> {
        if self.peek() == Some(c) {
            self.i += 1;
            Ok(())
        } else {
            Err(format!("expected '{}' at {}", c as char, self.i))
        }
    }

    fn value(&mut self) -> Result<Json, String> {
        match self.peek() {
            Some(b'{') => self.items(b'}', true).map(|v| {
                Json::Obj(
                    v.into_iter()
                        .map(|(k, v)| (k.unwrap_or_default(), v))
                        .collect(),
                )
            }),
            Some(b'[') => self
                .items(b']', false)
                .map(|v| Json::Arr(v.into_iter().map(|(_, v)| v).collect())),
            Some(b'"') => self.string().map(Json::Str),
            Some(b't') => self.word("true", Json::Bool(true)),
            Some(b'f') => self.word("false", Json::Bool(false)),
            Some(b'n') => self.word("null", Json::Null),
            Some(_) => self.number(),
            None => Err("unexpected end".into()),
        }
    }

    /// Items of an object (with keys) or an array, after its opening bracket.
    fn items(&mut self, close: u8, keyed: bool) -> Result<Vec<(Option<String>, Json)>, String> {
        self.i += 1;
        let mut out = Vec::new();
        if self.peek() == Some(close) {
            self.i += 1;
            return Ok(out);
        }
        loop {
            let key = if keyed {
                self.ws();
                let k = self.string()?;
                self.expect(b':')?;
                Some(k)
            } else {
                None
            };
            out.push((key, self.value()?));
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(c) if c == close => {
                    self.i += 1;
                    return Ok(out);
                }
                _ => return Err(format!("expected ',' or '{}' at {}", close as char, self.i)),
            }
        }
    }

    fn string(&mut self) -> Result<String, String> {
        if self.b.get(self.i) != Some(&b'"') {
            return Err(format!("expected a string at {}", self.i));
        }
        self.i += 1;
        let mut out = Vec::new();
        while let Some(&c) = self.b.get(self.i) {
            self.i += 1;
            match c {
                b'"' => return String::from_utf8(out).map_err(|e| e.to_string()),
                b'\\' => {
                    let e = *self.b.get(self.i).ok_or("unexpected end")?;
                    self.i += 1;
                    out.push(match e {
                        b'n' => b'\n',
                        b't' => b'\t',
                        b'r' => b'\r',
                        b'u' => return Err("\\u escapes are not supported".into()),
                        other => other,
                    });
                }
                _ => out.push(c),
            }
        }
        Err("unterminated string".into())
    }

    fn word(&mut self, w: &str, v: Json) -> Result<Json, String> {
        if self.b[self.i..].starts_with(w.as_bytes()) {
            self.i += w.len();
            Ok(v)
        } else {
            Err(format!("unexpected text at {}", self.i))
        }
    }

    fn number(&mut self) -> Result<Json, String> {
        let start = self.i;
        while self
            .b
            .get(self.i)
            .is_some_and(|c| matches!(c, b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'))
        {
            self.i += 1;
        }
        std::str::from_utf8(&self.b[start..self.i])
            .ok()
            .and_then(|s| s.parse().ok())
            .map(Json::Num)
            .ok_or(format!("unexpected text at {start}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_nested_objects_numbers_and_flags() {
        let v = parse(r#" {"set": {"speed_scale": 1.5e0, "x": -2}, "on": true, "l": [1, null], "s": "a\"b"} "#)
            .unwrap();
        let set = v.get("set").unwrap();
        assert_eq!(set.get("speed_scale"), Some(&Json::Num(1.5)));
        assert_eq!(set.get("x"), Some(&Json::Num(-2.0)));
        assert_eq!(v.get("on"), Some(&Json::Bool(true)));
        assert_eq!(
            v.get("l"),
            Some(&Json::Arr(vec![Json::Num(1.0), Json::Null]))
        );
        assert_eq!(v.get("s"), Some(&Json::Str("a\"b".into())));
    }

    #[test]
    fn rejects_broken_text() {
        for bad in [
            "",
            "{",
            "{\"a\" 1}",
            "{\"a\":1,}",
            "[1 2]",
            "tru",
            "{\"a\":1} x",
            "\"open",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }
}
