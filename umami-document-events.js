(() => {
  if (window.__umamiDocumentEvents) return;
  window.__umamiDocumentEvents = true;

  function describe(anchor) {
    const href = anchor.getAttribute("href");
    if (!href || href.startsWith("#")) return null;

    let url;
    try {
      url = new URL(href, document.baseURI);
    } catch {
      return null;
    }
    if (!/^https?:$/.test(url.protocol)) return null;

    const path = url.pathname.toLowerCase();
    const host = url.hostname.toLowerCase();
    let type;
    const extension = path.match(/\.(pdf|docx?|pptx?|xlsx?|csv|txt|tex|bib|zip)$/);
    if (extension) type = extension[1];
    else if (/(^|\.)arxiv\.org$/.test(host) && /^\/(abs|pdf|html)\//.test(path)) type = "arxiv";
    else if (/^(dx\.)?doi\.org$/.test(host)) type = "doi";
    else if (/(^|\.)zenodo\.org$/.test(host) && /^\/records?\//.test(path)) type = "zenodo";
    else if (/\/(reports?|papers?|docs?)(\/|$)/.test(path)) type = "report";
    else return null;

    let file = url.pathname.split("/").filter(Boolean).pop() || "";
    try {
      file = decodeURIComponent(file);
    } catch {
      // Keep the original path segment if it contains a malformed escape.
    }
    const title = (anchor.getAttribute("aria-label") || anchor.textContent || file).replace(/\s+/g, " ").trim().slice(0, 180);

    return {
      page: window.location.pathname,
      url: url.href.slice(0, 500),
      title,
      file: file.slice(0, 180),
      type,
    };
  }

  function trackDocument(event) {
    if ((event.type === "click" && event.button !== 0) || (event.type === "auxclick" && event.button !== 1)) return;
    const element = event.target instanceof Element ? event.target : event.target?.parentElement;
    const anchor = element?.closest("a[href]");
    if (!anchor || anchor.closest("[data-umami-event]")) return;
    const data = describe(anchor);
    if (!data || typeof window.umami?.track !== "function") return;

    try {
      const pending = window.umami.track("Document click", data);
      if (pending && typeof pending.catch === "function") pending.catch(() => {});
    } catch {
      // Analytics must never interrupt opening a document.
    }
  }

  document.addEventListener("click", trackDocument, true);
  document.addEventListener("auxclick", trackDocument, true);
})();
