//! The agent's listener: TCP, then TLS that demands the caller's certificate. What the handshake learns is the caller's
//! common name, handed to every request as [`Peer`]; nothing else about a caller is believed.

use axum::serve::{IncomingStream, Listener};
use rii_tls::Tls;
use std::time::Duration;
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::mpsc;
use tokio_rustls::server::TlsStream;

/// Who is calling: the common name of the certificate the CA signed for the caller (a device name, `operator`, `ui`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Peer(pub String);

/// How long a caller has to finish its handshake. A connection that dawdles does not hold up the others (each is shaken
/// hands with in its own task) and is dropped after this.
const HANDSHAKE: Duration = Duration::from_secs(10);

pub struct TlsListener {
    rx: mpsc::Receiver<(TlsStream<TcpStream>, Peer)>,
    local: std::net::SocketAddr,
}

impl TlsListener {
    /// Takes over `tcp`. A caller with no certificate, with one the CA did not sign, an expired one, or one without a name,
    /// is dropped in the handshake and never reaches a route.
    pub fn new(tcp: TcpListener, tls: &Tls) -> std::io::Result<TlsListener> {
        let local = tcp.local_addr()?;
        let acceptor = tokio_rustls::TlsAcceptor::from(tls.server_config());
        let (tx, rx) = mpsc::channel(64);
        tokio::spawn(async move {
            loop {
                let tcp_stream = tokio::select! {
                    r = tcp.accept() => match r {
                        Ok((s, _)) => s,
                        Err(_) => {
                            tokio::time::sleep(Duration::from_millis(100)).await;
                            continue;
                        }
                    },
                    _ = tx.closed() => return,
                };
                let (acceptor, tx) = (acceptor.clone(), tx.clone());
                tokio::spawn(async move {
                    let Ok(Ok(stream)) =
                        tokio::time::timeout(HANDSHAKE, acceptor.accept(tcp_stream)).await
                    else {
                        return;
                    };
                    let name = stream
                        .get_ref()
                        .1
                        .peer_certificates()
                        .and_then(|c| c.first())
                        .and_then(rii_tls::peer_name);
                    if let Some(name) = name {
                        let _ = tx.send((stream, Peer(name))).await;
                    }
                });
            }
        });
        Ok(TlsListener { rx, local })
    }
}

impl Listener for TlsListener {
    type Io = TlsStream<TcpStream>;
    type Addr = Peer;

    async fn accept(&mut self) -> (Self::Io, Self::Addr) {
        match self.rx.recv().await {
            Some(x) => x,
            None => std::future::pending().await,
        }
    }

    fn local_addr(&self) -> std::io::Result<Self::Addr> {
        Ok(Peer(self.local.to_string()))
    }
}

impl axum::extract::connect_info::Connected<IncomingStream<'_, TlsListener>> for Peer {
    fn connect_info(stream: IncomingStream<'_, TlsListener>) -> Self {
        stream.remote_addr().clone()
    }
}
