module server

import net.http
import net.urllib
import time

// LocalTransport bridges the standard bounded HTTP parser to the native
// dispatcher. Restrict the teaching/workstation server to loopback.
struct LocalTransport {
	engine HTTPServer
}

fn (mut transport LocalTransport) handle(req http.Request) http.Response {
	url := urllib.parse(req.url) or {
		return native_http_response(bad_request('invalid request URL'))
	}
	values := urllib.parse_query(url.raw_query) or {
		return native_http_response(bad_request('invalid query encoding'))
	}
	mut query := map[string]string{}
	for entry in values.data {
		if entry.key in query {
			return native_http_response(bad_request('duplicate query parameter'))
		}
		query[entry.key] = entry.value
	}
	method := req.method.str().to_upper()
	if method != 'OPTIONS' {
		expected := if url.path == '/api/v1/match' { 'POST' } else { 'GET' }
		if method != expected {
			return native_http_response(HTTPResponse{
				status_code: 405
				status_text: 'Method Not Allowed'
				content_type: 'application/json'
				body: '{"error":"method not allowed"}'
			})
		}
	}
	response := transport.engine.dispatch(HTTPRequest{
		method: method
		path: url.path
		query_params: query
		body: req.data
	})
	return native_http_response(response)
}

fn native_http_response(response HTTPResponse) http.Response {
	body := if response.is_binary { response.binary_body.bytestr() } else { response.body }
	return http.new_response(http.ResponseConfig{
		status: http.status_from_int(response.status_code)
		body: body
		header: http.new_header_from_map({
			http.CommonHeader.content_type: response.content_type
			http.CommonHeader.content_length: body.len.str()
		})
	})
}

// listen_local serves on a bounded local socket; there is no public deployment.
pub fn (s &HTTPServer) listen_local() ! {
	if s.config.host !in ['127.0.0.1', 'localhost'] || s.config.port < 1 || s.config.port > 65535 {
		return error('expected a loopback host and valid TCP port')
	}
	mut listener := http.Server{
		addr: '127.0.0.1:${s.config.port}'
		handler: LocalTransport{engine: *s}
		worker_num: 1
		max_keep_alive_requests: 32
		pool_channel_slots: 16
		read_header_timeout: 3 * time.second
		read_timeout: 3 * time.second
		write_timeout: 3 * time.second
		max_http1_request_body_size: 1024 * 1024
	}
	listener.listen_and_serve()
	return error('native listener exited')
}
